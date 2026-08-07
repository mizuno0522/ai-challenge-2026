#!/usr/bin/env python3
"""横コリドーを出す実装の検証ハーネス（シミュレータ不要、本物の格子とレースライン）。

「他車を膨張させて避ける」から「通れる隙間を探す」へ替えるにあたり、
横コリドーを出す処理が2つある状態を1本に決めるための実測。

  A = update_simple_path_constraints_horizon()
      経路構築時に測った静的な幅 wp.ub/wp.lb から margin を引くだけ。他車を見ない。
  C = A + subtract_obstacles()
      A の静的コリドーから、他車の円を法線軸へ射影した区間を引く。格子を使わない。

占有格子を毎tickレイキャストしていた B (update_path_constraints) は 2026-08-07 に
削除した。理由は下の試験1〜3が示すとおりで、経緯は
core/reference_path.py の subtract_obstacles() の docstring に記録してある。

使い方:
    python3 scripts/gap_verify.py

依存: numpy / scipy / scikit-image / matplotlib（osqp は import されるだけなので不要）
"""
import math
import sys
import time
import types
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG))
# reference_path は osqp を import するが QP は MPC.py 側にあり、ここでは使わない。
sys.modules.setdefault("osqp", types.ModuleType("osqp"))

from multi_purpose_mpc_ros.core.map import Map, Obstacle          # noqa: E402
from multi_purpose_mpc_ros.core.reference_path import ReferencePath  # noqa: E402
from multi_purpose_mpc_ros.core.utils import load_ref_path, wrap_to_pi  # noqa: E402

N = 20
SAFETY_MARGIN = 0.906          # config.yaml bicycle_model.safety_margin
CAR_L, CAR_W = 1.0, 1.28
V2X_RADIUS = 0.5               # config.yaml v2x_obstacle_avoidance.vehicle_radius
MIN_SEG = 0.1                  # update_path_constraints の min_segment_length


def build():
    m = Map(str(PKG / "env/final_ver3/occupancy_grid_map.yaml"))
    wp_x, wp_y, _, _ = load_ref_path(
        str(PKG / "env/final_ver3/traj_mincurv_opt2.csv"))
    rp = ReferencePath(m, wp_x, wp_y, 0.6, 2, 6.0, True)
    rp.update_simple_path_constraints(N, SAFETY_MARGIN)
    return m, rp


# ------------------------------------------- C: 製品コードの subtract_obstacles
def analytic_corridor(rp, wp_id, N, safety_margin, rivals,
                      rival_margin_scale=1.0, band=None):
    """静的コリドー(A) + 他車の解析的な引き算(C)。製品コードをそのまま呼ぶ。"""
    ub, lb = rp.update_simple_path_constraints_horizon(wp_id, N, safety_margin)
    return rp.subtract_obstacles(wp_id, N, ub, lb, rivals, safety_margin,
                                 rival_margin_scale, band)


def rivals_along(rp, start, count, lateral, radius=V2X_RADIUS):
    """参照線から lateral[m] のところに他車を1列に並べる。"""
    out = []
    for i in range(count):
        wp = rp.get_waypoint(start + i)
        nx, ny = -math.sin(wp.psi), math.cos(wp.psi)
        out.append((wp.x + nx * lateral, wp.y + ny * lateral, radius))
    return out


def rival_blocks(wp, rivals):
    """この waypoint の横断線上で他車が占める区間（margin なし）。"""
    out = []
    c, s = math.cos(wp.psi), math.sin(wp.psi)
    for cx, cy, r in rivals:
        dx, dy = cx - wp.x, cy - wp.y
        h2 = r ** 2 - (dx * c + dy * s) ** 2
        if h2 > 0:
            dn = -dx * s + dy * c
            h = math.sqrt(h2)
            out.append((dn - h, dn + h))
    return out


# ============================ 0. update_simple_path_constraints のベクトル化が等価か
def _reference_impl(rp, N, safety_margin):
    """ベクトル化前の update_simple_path_constraints（比較用に原文のまま保持）。"""
    ub_l, lb_l, dub_l, dlb_l = [], [], [], []
    for wp_id in range(rp.n_waypoints - 1):
        for n in range(N):
            wp = rp.get_waypoint(wp_id + n)
            ub_sm = wp.ub - safety_margin
            lb_sm = wp.lb + safety_margin
            if ub_sm < lb_sm:
                ub_sm = 0.0
                lb_sm = 0.0
            angle_ub = wrap_to_pi(math.pi / 2 + wp.psi)
            angle_lb = wrap_to_pi(-math.pi / 2 + wp.psi)
            ub_ls = wp.x + ub_sm * np.cos(angle_ub), wp.y + ub_sm * np.sin(angle_ub)
            lb_ls = wp.x - lb_sm * np.cos(angle_lb), wp.y - lb_sm * np.sin(angle_lb)
            ub_l.append(ub_sm); lb_l.append(lb_sm)
            dub_l.append(ub_ls); dlb_l.append(lb_ls)
    R = rp.n_waypoints - 1
    return (np.array(ub_l).reshape(R, N), np.array(lb_l).reshape(R, N),
            np.array(dub_l).reshape(R, N, 2), np.array(dlb_l).reshape(R, N, 2))


def test_vectorised_equivalence(rp):
    print("\n=== 0. update_simple_path_constraints のベクトル化は等価か ===")
    t = time.perf_counter()
    ref = _reference_impl(rp, N, SAFETY_MARGIN)
    t_old = (time.perf_counter() - t) * 1e3
    t = time.perf_counter()
    rp.update_simple_path_constraints(N, SAFETY_MARGIN)
    t_new = (time.perf_counter() - t) * 1e3
    got = (rp.path_constraints[0], rp.path_constraints[1],
           rp.border_cells.dynamic_upper_bounds, rp.border_cells.dynamic_lower_bounds)
    ok = True
    for nm, a, b in zip(("ub", "lb", "border_ub", "border_lb"), ref, got):
        a, b = np.asarray(a, float), np.asarray(b, float)
        if a.shape != b.shape:
            print(f"   {nm}: shape {a.shape} != {b.shape} -> FAIL")
            ok = False
            continue
        d = float(np.max(np.abs(a - b)))
        print(f"   {nm}: 最大差 {d:.3e}  ビット一致 {bool(np.array_equal(a, b))}")
        ok = ok and d == 0.0
    print(f"   費用 旧 {t_old:.1f} ms -> 新 {t_new:.3f} ms  "
          f"({t_old / max(t_new, 1e-9):.0f}x)  {'PASS' if ok else 'FAIL'}")
    return ok


# ================================== 1. 他車が居なければ C は A と完全一致すること
def test_no_rivals(rp):
    print("\n=== 1. 他車が居なければ C は A と完全一致するか ===")
    print("   （一致しないなら清走の挙動が変わる＝退行のリスク）")
    worst = 0.0
    for wp_id in range(0, rp.n_waypoints - N - 2):
        ubA, lbA = rp.update_simple_path_constraints_horizon(wp_id, N, SAFETY_MARGIN)
        ubC, lbC = rp.subtract_obstacles(wp_id, N, ubA, lbA, [], SAFETY_MARGIN)
        worst = max(worst, float(np.max(np.abs(np.asarray(ubC) - np.asarray(ubA)))),
                    float(np.max(np.abs(np.asarray(lbC) - np.asarray(lbA)))))
    print(f"   最大の差: {worst:.9f} m  -> {'PASS' if worst == 0.0 else 'FAIL'}")
    return worst == 0.0


# ============================================================== 2. C の費用
def test_cost(rp):
    print("\n=== 2. C の費用（制御周期 40Hz = 25.0 ms/tick が予算）===")
    ok = True
    for label, rivals in [
            ("他車なし",              []),
            ("他車1台(3サンプル)",     rivals_along(rp, 38, 3, 0.7)),
            ("他車3台(各3サンプル)",   rivals_along(rp, 38, 3, 0.7) +
                                      rivals_along(rp, 38, 3, -0.7) +
                                      rivals_along(rp, 38, 3, 0.0)),
            ("走路中央を1列28個",     rivals_along(rp, 38, 28, 0.0)),
    ]:
        ts = []
        for wp_id in range(30, 60):
            ubA, lbA = rp.update_simple_path_constraints_horizon(
                wp_id, N, SAFETY_MARGIN)
            t = time.perf_counter()
            rp.subtract_obstacles(wp_id, N, ubA, lbA, rivals, SAFETY_MARGIN,
                                  0.3, (-1.0, 1.0))
            ts.append((time.perf_counter() - t) * 1e3)
        mean, mx = float(np.mean(ts)), float(np.max(ts))
        good = mx < 2.0
        ok = ok and good
        print(f"   {label:<22} mean {mean:6.3f} ms  max {mx:6.3f} ms  "
              f"{'PASS' if good else 'FAIL'}")
    return ok


# ============================================ 3. C は他車と重なるコリドーを出さない
def test_safety(rp):
    print("\n=== 3. C の出したコリドーが他車と重なっていないか ===")
    print("   （重なる = その実装は他車の上を走ってよいと言っている）")
    ok = True
    for label, lat in [("参照線+0.7m", 0.7), ("参照線-0.7m", -0.7),
                       ("走路中央", 0.0)]:
        rivals = rivals_along(rp, 38, 28, lat)
        hit = total = collapsed = 0
        for wp_id in range(30, 60):
            ub, lb = analytic_corridor(rp, wp_id, N, SAFETY_MARGIN, rivals,
                                       rival_margin_scale=1.0)
            for k in range(N):
                blocks = rival_blocks(rp.get_waypoint(wp_id + k), rivals)
                if not blocks:
                    continue
                total += 1
                if ub[k] - lb[k] <= 1e-9:
                    collapsed += 1
                    continue
                if any(lb[k] < b1 and ub[k] > b0 for b0, b1 in blocks):
                    hit += 1
        d = max(total, 1)
        good = hit == 0
        ok = ok and good
        print(f"   他車を {label:<12} : 重なり {hit:4d}/{total} "
              f"({hit/d*100:.1f}%)  コリドーを潰した {collapsed:4d} "
              f"({collapsed/d*100:.1f}%)  {'PASS' if good else 'FAIL'}")
    return ok


# ==================================================== 4. 帯が隙間を選び分けるか
def test_band_selection(rp):
    print("\n=== 4. 探索帯 band が、いま居る側の隙間を選ぶか ===")
    target = None
    for wid in range(rp.n_waypoints - N - 2):
        lo = min(rp.get_waypoint(wid + n).lb + SAFETY_MARGIN for n in range(N))
        hi = min(rp.get_waypoint(wid + n).ub - SAFETY_MARGIN for n in range(N))
        if hi > 1.6 and lo < -1.6:
            target = (wid, lo, hi)
            break
    if target is None:
        print("   両側に隙間を作れる地点が無い")
        return False
    wid, lo, hi = target
    print(f"   wp_id={wid} 静的コリドー [{lo:+.2f}, {hi:+.2f}]、参照線上に他車を1列")
    rivals = [(rp.get_waypoint(wid + i - 2).x, rp.get_waypoint(wid + i - 2).y,
               V2X_RADIUS) for i in range(N + 6)]
    prev, switched, worst = None, False, 0
    for e_y in (-2.0, -1.5, -1.0, 0.0, 1.0, 1.5, 2.0):
        ub, lb = analytic_corridor(rp, wid, N, SAFETY_MARGIN, rivals,
                                   band=(e_y - 1.0, e_y + 1.0))
        mid = float(np.median((np.asarray(ub) + np.asarray(lb)) / 2.0))
        worst = max(worst, int(np.sum((np.asarray(lb) < 1.406) &
                                      (np.asarray(ub) > -1.406) &
                                      (np.asarray(ub) - np.asarray(lb) > 1e-9))))
        print(f"     e_y={e_y:+.1f} -> [{np.median(lb):+.2f}, {np.median(ub):+.2f}] "
              f"{'左(+)' if mid > 0 else '右(-)'}")
        if prev is not None and (mid > 0) != (prev > 0):
            switched = True
        prev = mid
    good = switched and worst == 0
    print(f"   帯に応じて隙間が切り替わる: {'YES' if switched else 'NO'} / "
          f"他車と重なったステップ {worst}/{N}  {'PASS' if good else 'FAIL'}")
    return good


# ================================== 5. rival_margin_scale が隙間の生存を左右するか
def test_rival_margin(rp):
    print("\n=== 5. rival_margin_scale で通れる隙間が残るか ===")
    rivals = rivals_along(rp, 38, 28, 0.0)
    res = {}
    for scale in (1.0, 0.3):
        alive = total = 0
        for wp_id in range(30, 60):
            ub, lb = analytic_corridor(rp, wp_id, N, SAFETY_MARGIN, rivals,
                                       rival_margin_scale=scale)
            for k in range(N):
                if not rival_blocks(rp.get_waypoint(wp_id + k), rivals):
                    continue
                total += 1
                if ub[k] - lb[k] > 1e-9:
                    alive += 1
        res[scale] = (alive, total)
        print(f"   scale={scale}: 通れる隙間が残ったステップ {alive}/{total} "
              f"({alive/max(total,1)*100:.1f}%)")
    good = res[0.3][0] >= res[1.0][0]
    print(f"   絞ると隙間が減らない: {'PASS' if good else 'FAIL'}")
    return good


# ================================ 6. 隙間が潰れる場面で安全な点を選んでいるか
def test_collapse(rp):
    """通れる隙間が無いときに潰す先が、他車の**内側**になっていないかを見る。

    潰す理由は2つあり、要求が違うので分けて数える:
      (a) 隙間はあるが MIN_GAP_WIDTH より狭い
          -> 潰した点は必ず他車と他車の**あいだ**でなければならない。
             ここを静的コリドーの中点にしていたのが 2026-08-07 に直した欠陥で、
             旧レイキャスト実装が「回避を諦めて全幅に戻す」のと同じ壊れ方だった。
      (b) 断面が他車に完全に覆われている
          -> **安全な点が定義上存在しない**。どこを選んでも他車の内側になるので、
             ここを failure に数えるのは誤り。コリドーを潰して「前へ出るな」と
             伝えるのが正しい振る舞いで、減速側(bt_navigator の追従層)が引き取る。

    試験3〜5の配置では一度も潰れないので、意図的に潰れる配置を作る。
    """
    print("\n=== 6. 隙間が潰れる場面で、潰した先は他車の外か ===")
    narrow = narrow_bad = covered = 0
    for wp_id in range(30, 60):
        ubA, lbA = rp.update_simple_path_constraints_horizon(wp_id, N, SAFETY_MARGIN)
        ubA, lbA = np.asarray(ubA, float), np.asarray(lbA, float)
        rivals = []
        for k in range(N + 4):
            wp = rp.get_waypoint(wp_id + k - 2)
            j = min(max(k - 2, 0), N - 1)
            width = float(ubA[j] - lbA[j])
            mid = 0.5 * float(ubA[j] + lbA[j])
            r = width / 4.0
            nx, ny = -math.sin(wp.psi), math.cos(wp.psi)
            for sgn in (+1, -1):
                d = mid + sgn * (r + 0.02)      # 中央に 0.04m だけ残す
                rivals.append((wp.x + nx * d, wp.y + ny * d, r))
        ub, lb = rp.subtract_obstacles(wp_id, N, ubA, lbA, rivals, 0.0)
        for k in range(N):
            blocks = rival_blocks(rp.get_waypoint(wp_id + k), rivals)
            if not blocks or ub[k] - lb[k] > 1e-9:
                continue
            pt = 0.5 * (ub[k] + lb[k])
            # 安全な点が存在したかを独立に判定する
            free = [(float(lbA[k]), float(ubA[k]))]
            for b0, b1 in blocks:
                nxt = []
                for g0, g1 in free:
                    if b1 <= g0 or b0 >= g1:
                        nxt.append((g0, g1))
                        continue
                    if b0 > g0:
                        nxt.append((g0, b0))
                    if b1 < g1:
                        nxt.append((b1, g1))
                free = nxt
            if free:
                narrow += 1
                narrow_bad += any(b0 < pt < b1 for b0, b1 in blocks)
            else:
                covered += 1
    if narrow == 0:
        print("   狭い隙間で潰す場面を作れなかった（試験配置の問題）-> FAIL")
        return False
    ok = narrow_bad == 0
    print(f"   (a) 隙間はあるが狭くて潰した : {narrow:4d}  うち他車の内側 {narrow_bad}  "
          f"{'PASS' if ok else 'FAIL'}")
    print(f"   (b) 断面が完全に覆われて潰した: {covered:4d}  "
          f"（安全な点が存在しないので判定対象外）")
    return ok


if __name__ == "__main__":
    print("loading map + reference path ...")
    m, rp = build()
    print(f"  {m.data.shape} = {m.data.size} cells / {rp.n_waypoints} waypoints")
    results = [
        test_vectorised_equivalence(rp),
        test_no_rivals(rp),
        test_cost(rp),
        test_safety(rp),
        test_band_selection(rp),
        test_rival_margin(rp),
        test_collapse(rp),
    ]
    print("\n=== ALL PASS ===" if all(results) else "\n=== FAILURES ===")
    sys.exit(0 if all(results) else 1)
