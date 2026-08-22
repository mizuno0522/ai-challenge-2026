#!/usr/bin/env python3
"""🤝 ゲートの true_clearance を **検閲なしで** 測る。

なぜ要るか（2026-08-22）
------------------------
`🤝 横に出切るまで詰めない` のログ行は **`true_clearance < required` のときにしか出ない**。
その分布を集計して「最大1.19m ＝ 要求1.20mに一度も到達しない」と読んだが、**誤り**。
閾値の直下で切られているだけで、到達した tick は標本に入っていない。
（掃引ガードで踏んだ「陽性対照が検閲されている」と同じ罠。）

正しく測るには mcap から再構成する。実装の式（action_nodes.cpp:2879）:

    true_rival_clearance = |ego_lateral_from_base − front_vehicle_lateral|

どちらも「**その車の位置での参照線からの横距離**」。⚠️ 自車姿勢基準ではない
（2026-08-01 に姿勢基準へ変えて差し戻している。相手がカーブの先だと横成分が
 巨大になり、中央9.44m・最大38.86m で速度制限が事実上無効化された）。

ゲートが効く条件も揃える: **gap < 6.0m**（kNoCloseGapM）のときだけ。

⚠️ 幾何の制約: 両車の半幅の和 **1.30m が「車体がちょうど接触する中心間距離」**。
   現在の要求 1.20 と下限 1.10 は**すでにその内側**。閾値を下げる提案をするなら、
   「接触を許可している」ことを自覚したうえでやること。

使い方: python3 clearance_uncensored.py <run_dir> [run_dir ...]
"""
import argparse, math, os
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PKG = ("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
       "multi_purpose_mpc_ros")
CSV = PKG + "/env/final_ver3/traj_mincurv_t48.csv"
CONTACT = 1.30          # 両車の半幅の和＝接触する中心間距離
GATE_GAP = 6.0          # kNoCloseGapM


def load_ref():
    a = np.loadtxt(CSV, delimiter=",", skiprows=1)
    return a[:, 1], a[:, 2], a[:, 3]     # x, y, psi


def lateral_from_base(px, py, rx, ry, rpsi):
    """参照線からの横距離（左が正）。最近傍点の法線へ射影する。"""
    i = np.argmin((rx - px) ** 2 + (ry - py) ** 2)
    dx, dy = px - rx[i], py - ry[i]
    return -math.sin(rpsi[i]) * dx + math.cos(rpsi[i]) * dy, i


def analyse(run, rx, ry, rpsi):
    bag = f"{run}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    if not os.path.exists(bag):
        return None
    ego, riv = [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            d = dec[sch.name](m.data); t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                p = d.pose.pose.position
                ego.append((t, p.x, p.y, d.twist.twist.linear.x))
            else:
                riv.append((t, [(v.position.x, v.position.y) for v in d.vehicles]))
    if not ego or not riv:
        return None
    ego = np.array(ego); rt = np.array([r[0] for r in riv])
    out = []
    for t, ex, ey, ev in ego:
        j = int(np.argmin(np.abs(rt - t)))
        if abs(rt[j] - t) > 0.5:
            continue
        el, ei = lateral_from_base(ex, ey, rx, ry, rpsi)
        for ox, oy in riv[j][1]:
            gap = math.hypot(ox - ex, oy - ey)
            if gap > GATE_GAP or gap < 0.05:
                continue            # ゲートが効く範囲だけ／自分自身を除く
            ol, oi = lateral_from_base(ox, oy, rx, ry, rpsi)
            out.append((abs(el - ol), gap, ev))
    return np.array(out) if out else None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("runs", nargs="+"); a = ap.parse_args()
    rx, ry, rpsi = load_ref()
    for run in a.runs:
        run = run.rstrip("/")
        for slot in ("d1", "d2", "d3"):
            d = f"{run}/{slot}"
            if not os.path.isdir(d):
                continue
            lg = f"{d}/autoware.log"
            who = "?"
            if os.path.exists(lg):
                t = open(lg, errors="ignore").read(4_000_000)
                who = "MPPI" if "mppi_controller" in t else (
                      "MPC" if "[mpc_controller" in t else "ghost")
            if who == "ghost":
                continue
            r = analyse(d, rx, ry, rpsi)
            if r is None:
                print(f"  {os.path.basename(run)} {slot} {who:5s} データなし"); continue
            c = r[:, 0]
            print(f"  {os.path.basename(run)} {slot} {who:5s} n={len(c):5d}  "
                  f"中央 {np.median(c):.2f}  p90 {np.percentile(c,90):.2f}  "
                  f"最大 {c.max():.2f}m  | >=1.20 **{100*np.mean(c>=1.20):.1f}%**  "
                  f">=1.10 {100*np.mean(c>=1.10):.1f}%  >=1.30(非接触) {100*np.mean(c>=CONTACT):.1f}%")
    print("\n  ⚠️ 1.30m 未満は**車体が重なる**中心間距離。閾値を下げる案は"
          "「接触を許可する」ことと同義になる区間がある。")


if __name__ == "__main__":
    main()
