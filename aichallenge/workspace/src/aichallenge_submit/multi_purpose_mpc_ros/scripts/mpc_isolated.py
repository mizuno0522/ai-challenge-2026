#!/usr/bin/env python3
"""MPC(QP) をシミュレータ抜きで回し、get_control() の内訳と N の影響を測る。

なぜ要るのか
------------
MPPI・Pure Pursuit・復帰には単体試験があるのに、**MPC だけ無かった**。
そのため QP まわりを触るたびに `make dev` を上げて 5〜10分待つことになり、
しかも 2026-08-08 には「1tick目は通るが2tick目で落ちる」バグ
（キャッシュ導入時に n_rate_constraints をブロック内に閉じ込めた）を
シミュレータ経由でしか発見できなかった。ここなら数秒で出る。

測れるもの:
  ・get_control() の内訳 [pre / lin / asm / setup / solve / relax] の実時間
  ・N を振ったときの1tickあたりのコスト
  ・複数tick連続で走らせたときの例外（状態を持つ最適化の回帰）
測れないもの:
  ・走りの良し悪し。ここは AWSIM の物理も遅れもノイズも無く、車は
    参照経路上を等速で進むだけ。**タイムや壁の判断には使えない。**

使い方:
    python3 mpc_isolated.py                    # 既定の N で 300tick
    python3 mpc_isolated.py --ticks 500
    python3 mpc_isolated.py --sweep-n 8 12 16 20 24
"""
import argparse
import os
import statistics
import sys
import time

import numpy as np
from scipy import sparse

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from multi_purpose_mpc_ros.core.MPC import MPC                      # noqa: E402
from multi_purpose_mpc_ros.core.map import Map                      # noqa: E402
from multi_purpose_mpc_ros.core.reference_path import ReferencePath  # noqa: E402
from multi_purpose_mpc_ros.core.spatial_bicycle_models import BicycleModel  # noqa: E402
from multi_purpose_mpc_ros.core.utils import load_ref_path          # noqa: E402

SHARE = os.path.join(PKG, "..", "multi_purpose_mpc_ros")


def build(cfg_dir, n_override=None):
    """mpc_controller の create_car / create_mpc と同じ手順で組み立てる。"""
    import yaml
    cfg = yaml.safe_load(open(os.path.join(cfg_dir, "config", "config.yaml")))
    env = os.path.join(cfg_dir, "env", "final_ver3")
    m = cfg["map"]
    map_ = Map(os.path.join(cfg_dir, m["yaml_path"])) if os.path.isabs(m["yaml_path"]) \
        else Map(os.path.join(cfg_dir, m["yaml_path"]))
    rp_cfg = cfg["reference_path"]
    wp_x, wp_y, _, _ = load_ref_path(os.path.join(cfg_dir, rp_cfg["csv_path"]))
    ref_path = ReferencePath(
        map_, wp_x, wp_y, rp_cfg["resolution"], rp_cfg["smoothing_distance"],
        rp_cfg["max_width"], rp_cfg["circular"])

    bm = cfg["bicycle_model"]
    mpc_cfg = cfg["mpc"]
    N = int(n_override if n_override is not None else mpc_cfg["N"])
    car = BicycleModel(ref_path, bm["length"], bm["width"],
                       1.0 / mpc_cfg["control_rate"],
                       safety_margin=bm.get("safety_margin"))
    delta_max = np.deg2rad(mpc_cfg["delta_max_deg"])
    v_max = mpc_cfg["v_max"] / 3.6
    state_constraints = {"xmin": np.array([-np.inf] * 3),
                         "xmax": np.array([np.inf] * 3)}
    input_constraints = {
        "umin": np.array([0.0, -np.tan(delta_max) / car.length]),
        "umax": np.array([v_max, np.tan(delta_max) / car.length])}
    car.reference_path.compute_speed_profile({
        "a_min": mpc_cfg["a_min"], "a_max": mpc_cfg["a_max"],
        "v_min": 0.0, "v_max": v_max, "ay_max": mpc_cfg["ay_max"]})
    mpc = MPC(car, N, sparse.diags(mpc_cfg["Q"]), sparse.diags(mpc_cfg["R"]),
              sparse.diags(mpc_cfg["QN"]), state_constraints, input_constraints,
              mpc_cfg["ay_max"],
              mpc_cfg["steer_rate_max"] / mpc_cfg["steering_tire_angle_gain_var"],
              mpc_cfg["wp_id_offset"], False, mpc_cfg["use_max_kappa_pred"])
    mpc.update_e_y_center_blend(float(mpc_cfg.get("e_y_center_blend", 1.0)))
    return cfg, car, mpc


def run(cfg_dir, ticks, n_override=None, verbose=True):
    cfg, car, mpc = build(cfg_dir, n_override)
    # 参照経路の先頭に車を置く
    wp = car.reference_path.get_waypoint(0)
    car.update_states(wp.x, wp.y, wp.psi)
    car.update_reference_path(car.reference_path)

    # 合計は内訳(pre/lin/asm/setup/solve)だけで取る。relax は同じ時間を含む注記。
    agg = {k: [] for k in ("pre", "lin", "asm", "setup", "solve", "relax")}
    SUMKEYS = ("pre", "lin", "asm", "setup", "solve")
    totals = []
    fails = 0
    for i in range(ticks):
        try:
            u, _ = mpc.get_control()
        except Exception as e:                      # noqa: BLE001
            fails += 1
            if fails <= 3:
                print("  ✗ tick %d で例外: %s: %s" % (i, type(e).__name__, e))
            if fails > 10:
                print("  中断（例外が多すぎる）")
                break
            continue
        snap = mpc.timing_snapshot()
        for k in agg:
            agg[k].append(snap[k])
        totals.append(sum(snap[k] for k in SUMKEYS))
        # 車を1ステップ進める（等速で参照経路上を移動する簡易プラント）
        if len(u) >= 2:
            car.drive([max(1.0, float(u[0])), float(u[1])])

    if not totals:
        print("  有効な tick が無かった")
        return None
    res = {
        "N": mpc.N, "ticks": len(totals), "fails": fails,
        "total_mean": statistics.mean(totals), "total_max": max(totals),
        "n_setup": mpc._n_setup, "n_update": mpc._n_update,
    }
    for k in agg:
        res[k] = statistics.mean(agg[k])
    if verbose:
        print("  N=%-3d tick=%-4d 例外=%d | 合計 平均%.2f/最悪%.2f ms | %s | "
              "記号解析%d回 値更新%d回"
              % (res["N"], res["ticks"], res["fails"], res["total_mean"],
                 res["total_max"],
                 "  ".join("%s %.2f" % (k, res[k]) for k in
                           ("pre", "lin", "asm", "setup", "solve", "relax")),
                 res["n_setup"], res["n_update"]))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config-dir", default=SHARE,
                    help="config/ と env/ を持つディレクトリ")
    ap.add_argument("--ticks", type=int, default=300)
    ap.add_argument("--sweep-n", type=int, nargs="*", default=None)
    args = ap.parse_args()

    cfg_dir = os.path.abspath(args.config_dir)
    print("config: %s" % cfg_dir)
    if args.sweep_n:
        print("=== N を振る（1tickあたりの内訳 [ms]）===")
        base = None
        for n in args.sweep_n:
            r = run(cfg_dir, args.ticks, n)
            if r and base is None:
                base = r
        return
    print("=== 既定の N で %d tick ===" % args.ticks)
    run(cfg_dir, args.ticks)


if __name__ == "__main__":
    main()
