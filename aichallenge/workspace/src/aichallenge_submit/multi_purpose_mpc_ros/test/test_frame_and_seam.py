"""A/B/C/E/G の陽性対照。**現行コードで落ち、修正後に通る**ことを狙って書いてある。

⚠️ 「正しい予測式はこれだ」という私の見立てに依存させないため、A は
   **回転不変性**（物理的に同一の場面はコースの向きに依らず同じコストでなければならない）
   で固定する。B は幾何の恒等式で固定する。
"""
import ast
import math
import os

import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import (
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig

import multi_purpose_mpc_ros as _pkg
PKG = os.path.dirname(os.path.dirname(os.path.abspath(_pkg.__file__)))


def _straight(theta, n=400, step=1.0):
    s = np.arange(n) * step
    x, y = s * math.cos(theta), s * math.sin(theta)
    return ReferenceArrays(x, y, np.full(n, theta), np.zeros(n), s,
                           np.full(n, 3.0), np.full(n, -3.0),
                           _NearestWaypointGrid(x, y, 0.25))


def _node_cfg(**kw):
    """mppi_controller が実際に組む設定（core の既定とは 6 箇所違う）。

    ⚠️ core の既定（a_max 1.5 / rollout_a_max 0）で書くと、予測の中で自車が速く加速して
       +x でも相手に追いつき、**両方 pen≈1 になって差が消える**＝試験が defect を素通しする。
       H（core とノードの既定が 6 箇所違う）がそのまま試験を無効化した実例。
    """
    return MPPIConfig(seed=7, a_max=2.0, v_max=10.0, v_cmd_max=12.5,
                      steer_realize_gain=0.515 * 1.639, steer_tau=0.25,
                      rollout_a_max=0.50, **kw)


def _obs_pen(theta, gap=12.0, v=6.0, rv=6.0, fix=True):
    """同速の相手が gap 先に居るときの相手コストの最大罰（0..1）。"""
    cfg = _node_cfg(obs_pred_body=fix)
    m = MPPI(cfg, _straight(theta))
    c, s = math.cos(theta), math.sin(theta)
    state = np.array([0.0, 0.0, theta, v])
    u = m._sample()
    X, Y, PSI, V = m._rollout(state, u)
    m._cost(X, Y, PSI, V, u, [(gap * c, gap * s, rv * c, rv * s)])
    return m.last_diag.get("obs_cap_pen_max", 0.0)


@pytest.mark.parametrize("gap", [12.0, 8.0])
@pytest.mark.parametrize("theta_deg", [45.0, 90.0, 180.0, 270.0])
def test_obstacle_cost_is_rotation_invariant(theta_deg, gap):
    """A: 物理的に同一の場面は、コースの向きを変えても同じ相手コストでなければならない。

    `obs_pred_body=True`（★A の修正）で成り立たなければならない。修正前は world 座標で
    予測して world-y 成分だけを潰すので、コースが world +y に沿う区間では
    **等速の前走車が止まった壁に見えた**（実測: +x で pen 0.000 に対し +y で 0.991）。
    """
    base = _obs_pen(0.0, gap, fix=True)
    got = _obs_pen(math.radians(theta_deg), gap, fix=True)
    assert abs(got - base) < 0.05, (
        f"コースの向き {theta_deg:.0f}°・gap {gap:.0f}m で相手コストが変わる: "
        f"+x {base:.3f} 対 {got:.3f}（回転不変でなければならない）")


def test_default_off_still_reproduces_the_defect():
    """既定（obs_pred_body=False）では回転不変性が**破れる**こと。

    これが通らなければ「既定 OFF ＝挙動不変」が偽か、つまみが配線されていない
    （[[dead_knobs_are_a_pattern]] の①到達しない型）。
    """
    base = _obs_pen(0.0, 12.0, fix=False)
    got = _obs_pen(math.pi / 2, 12.0, fix=False)
    assert got - base > 0.5, (
        f"既定でも回転不変になっている: +x {base:.3f} 対 +y {got:.3f}。"
        "つまみが効いていないか、既定が変わってしまっている")


def test_total_s_is_the_true_perimeter():
    """B: 閉じた参照線の周長は、閉じる線分を足したもの。ds[0] ではない。"""
    n = 8
    ang = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    x, y = 10.0 * np.cos(ang), 10.0 * np.sin(ang)
    seg = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
    # 継ぎ目だけ極端に短い実物と同じ形にする（実測 ds[0]=1.02 / ds[-1]=0.085）
    x = np.append(x, x[-1] + 0.9 * (x[0] - x[-1]))
    y = np.append(y, y[-1] + 0.9 * (y[0] - y[-1]))
    seg = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    ref = ReferenceArrays(x, y, np.zeros(len(x)), np.zeros(len(x)), s,
                          np.full(len(x), 3.0), np.full(len(x), -3.0),
                          _NearestWaypointGrid(x, y, 0.25))
    true_perimeter = float(s[-1] + seg[-1])
    m_fix = MPPI(MPPIConfig(seed=0, seam_fix=True), ref)
    assert abs(m_fix._total_s - true_perimeter) < 1e-6, (
        f"seam_fix=True でも周長が {m_fix._total_s - true_perimeter:+.3f} m ずれている")
    # 既定 OFF は従来どおり（＝つまみが生きている陽性対照）
    m_old = MPPI(MPPIConfig(seed=0, seam_fix=False), ref)
    assert m_old._total_s > true_perimeter + 0.1, (
        "既定 OFF なのに周長が直っている＝つまみが配線されていない")


def test_mppi_can_change_sdf_margin_without_replacing_cfg():
    """E: 宿主が margin を差し替えても cfg の共有が切れてはいけない。

    切れると走行中の重み差し替え（w_cte 等）と K 自動調整が解く器へ届かなくなる。
    """
    cfg = MPPIConfig(seed=0)
    m = MPPI(cfg, _straight(0.0))
    assert m.cfg is cfg
    assert hasattr(m, "set_sdf_margin"), "set_sdf_margin が無い（宿主が cfg を差し替えている）"
    m.set_sdf_margin(0.9)
    assert m.cfg is cfg, "margin の差し替えで cfg の共有が切れた"
    assert abs(cfg.sdf_margin - 0.9) < 1e-9


def test_closing_active_is_reset_when_overtaking():
    """G: OVERTAKE の枝でも closing_active を毎 tick 明示しなければならない。

    立ちっぱなしだと宿主が hard_cap_force を出し続ける。
    """
    t = RaceTactics(TacticsConfig())
    ref = _straight(0.0)
    t.state = t.OVERTAKE
    t.closing_active = True          # 前の FOLLOW tick で立った状態
    state = np.array([0.0, 0.0, 0.0, 6.0])
    t.update(ref, state, 0.0, 0.0, [(30.0, 0.0, 6.0, 0.0)], 0.033, 8.0)
    assert t.closing_active is False, "OVERTAKE 中に closing_active が持ち越された"


def test_no_declare_parameter_outside_init():
    """C: declare_parameter は __init__ の中か has_parameter ガードの下だけ。

    購読コールバックの中で宣言すると 2 度目に ParameterAlreadyDeclaredException で
    ノードごと落ちる（pit_close_sigma で一度踏んで has_parameter ガードを入れてある）。
    """
    path = os.path.join(PKG, "multi_purpose_mpc_ros", "mppi_controller.py")
    tree = ast.parse(open(path).read())
    bad = []
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
        for fn in [n for n in cls.body if isinstance(n, ast.FunctionDef)]:
            if fn.name == "__init__":
                continue
            src = ast.get_source_segment(open(path).read(), fn) or ""
            for node in ast.walk(fn):
                if (isinstance(node, ast.Call)
                        and isinstance(node.func, ast.Attribute)
                        and node.func.attr == "declare_parameter"):
                    if "has_parameter" not in src:
                        bad.append(f"{fn.name}:{node.lineno}")
    assert not bad, f"__init__ の外で無防備な declare_parameter: {bad}"


def test_broken_reference_heading_does_not_reverse_the_rival():
    """A の修正が**新しい不具合**にならないこと。

    参照線の向きは継ぎ目で壊れている（実測: 最終行の接線が 94° 誤り）。そこで縦横に
    分解すると相手の前進を逆向きに外挿しかねない。相手の進行方向と 90° 以上食い違う
    参照方位は信用せず、相手の進行方向を軸にして素直に外挿する。
    """
    n = 60
    x = np.arange(n, dtype=float)
    y = np.zeros(n)
    psi = np.zeros(n)
    psi[30] = math.pi          # ★1 点だけ 180° 壊す（継ぎ目の再現）
    ref = ReferenceArrays(x, y, psi, np.zeros(n), x.copy(),
                          np.full(n, 3.0), np.full(n, -3.0),
                          _NearestWaypointGrid(x, y, 0.25))
    m = MPPI(_node_cfg(obs_pred_body=True), ref)
    state = np.array([0.0, 0.0, 0.0, 6.0])
    u = m._sample()
    X, Y, PSI, V = m._rollout(state, u)
    # 壊れた wp のところに、+x へ 8 m/s で走る相手を置く
    m._cost(X, Y, PSI, V, u, [(30.0, 0.0, 8.0, 0.0)])
    pen_broken = m.last_diag.get("obs_cap_pen_max", 0.0)
    # 同じ相手を、壊れていない参照線で
    ref_ok = ReferenceArrays(x, y, np.zeros(n), np.zeros(n), x.copy(),
                             np.full(n, 3.0), np.full(n, -3.0),
                             _NearestWaypointGrid(x, y, 0.25))
    m2 = MPPI(_node_cfg(obs_pred_body=True), ref_ok)
    u2 = m2._sample()
    X2, Y2, PSI2, V2 = m2._rollout(state, u2)
    m2._cost(X2, Y2, PSI2, V2, u2, [(30.0, 0.0, 8.0, 0.0)])
    pen_ok = m2.last_diag.get("obs_cap_pen_max", 0.0)
    assert abs(pen_broken - pen_ok) < 0.05, (
        f"壊れた参照方位で結果が変わる: 壊れ {pen_broken:.3f} 対 正常 {pen_ok:.3f}。"
        "ガードが効いていない＝修正が継ぎ目で新しい不具合になる")


# --- 閉じた折れ線の末尾の複製点（2026-09-09）------------------------------
def _closing_tangent_error(x, y):
    """末尾点の接線が、その手前の接線からどれだけ狂うか[deg]。"""
    psi = np.arctan2(np.diff(y, append=y[0]), np.diff(x, append=x[0]))
    return abs(math.degrees((psi[-1] - psi[-2] + math.pi) % (2 * math.pi) - math.pi))


def _closed_ring(closing):
    """末尾に「先頭点の複製」を足した閉じた折れ線。closing=0 が公式の形。"""
    n = 60
    th = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    x, y = 20.0 * np.cos(th), 20.0 * np.sin(th)
    return np.append(x, x[0] - closing), np.append(y, y[0])


@pytest.mark.parametrize("closing", [0.0, 0.0854])
def test_duplicated_endpoint_breaks_the_tangent(closing):
    """公式（完全複製 0.0000）と我々の線（0.0854 m）の**両方**で、
    末尾の複製点を独立した waypoint として読むと接線が壊れることを固定する。

    実測: 公式 raceline_awsim_30km.csv は 127.0°、env/final_ver3/traj_mincurv.csv は
    102.0°、我々の t48 は 94.2° 狂う。⚠️ データは正しい（closed polyline の表記）。
    """
    x, y = _closed_ring(closing)
    assert _closing_tangent_error(x, y) > 45.0, (
        f"閉じる線分 {closing} m の複製点なのに接線が壊れていない＝試験が defect を再現できていない")


@pytest.mark.parametrize("closing", [0.0, 0.0854])
def test_dropping_the_duplicate_repairs_the_tangent(closing):
    """複製点を落とせば接線が直る（★修正の内容）。"""
    x, y = _closed_ring(closing)
    sp = float(np.median(np.hypot(np.diff(x), np.diff(y))))
    cl = float(np.hypot(x[0] - x[-1], y[0] - y[-1]))
    assert cl < 0.5 * sp, "この fixture では複製と判定されない"
    assert _closing_tangent_error(x[:-1], y[:-1]) < 20.0, "落としても接線が直っていない"
