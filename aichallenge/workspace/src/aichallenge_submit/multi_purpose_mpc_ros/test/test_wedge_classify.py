"""楔の型の判定（§102.16・2026-09-09）。

⚠️ この段階では**計器**であって処置ではない。判定が正しいことだけを固定する。
実測の根拠（duel4 12 レース・後退 37 回）:
    壁型 65%（脱出まで中央 21.4 秒）／挟まれ型 11%／不明型 24%
"""
import sys
import types

# ホストに ROS が無いので最小スタブ（判定は ROS に触らない純関数）
for _n in ("rclpy", "rclpy.time", "std_msgs", "std_msgs.msg",
           "autoware_auto_control_msgs", "autoware_auto_control_msgs.msg",
           "autoware_auto_vehicle_msgs", "autoware_auto_vehicle_msgs.msg",
           "geometry_msgs", "geometry_msgs.msg"):
    sys.modules.setdefault(_n, types.ModuleType(_n))
for _m, _a in (("std_msgs.msg", ("Bool", "Float32MultiArray")),
               ("autoware_auto_control_msgs.msg", ("AckermannControlCommand",)),
               ("autoware_auto_vehicle_msgs.msg", ("GearCommand",)),
               ("geometry_msgs.msg", ("Pose2D",))):
    for _x in _a:
        setattr(sys.modules[_m], _x, type(_x, (), {}))

from multi_purpose_mpc_ros.core.escape_executor import (  # noqa: E402
    classify_wedge, WEDGE_INTENT, WEDGE_WALL, WEDGE_PINCHED, WEDGE_UNKNOWN)

INF = float("inf")


def test_intent_wins_over_everything():
    """戦術層の cap が小さい＝自分で止めている。**壁が近くても意図した停止**。

    運営が 09-09 に名指しした「停止中にスタックと判定されて後退してしまう」の正体。
    前に車が居なければ cap は inf なので、有限で小さいことが「自分で決めた」の証拠になる。
    """
    assert classify_wedge(0.0, 0.05, 1.0, 1.0) == WEDGE_INTENT
    assert classify_wedge(0.3, 9.0, INF, INF) == WEDGE_INTENT


def test_wall_type():
    """cap は開いているのに隅が壁に接している＝壁型。後退が正解（従来どおり）。

    実例（20260909-034022/d3）: 左後ろの隅が壁から 0.10 m、前は 7.45 m 空き、
    全開・フルロックを 12 秒出して 0.84 m しか動かなかった。
    """
    assert classify_wedge(INF, 0.10, 9.0, INF) == WEDGE_WALL


def test_pinched_type():
    """他車が近い（特に後方）＝挟まれ型。**後退すると当たる**。

    09-03 のルール変更で後退中の接触は CRASH かつ後退側の過失。
    """
    assert classify_wedge(INF, 1.50, 1.8, 1.8) == WEDGE_PINCHED
    # 後方だけ近い場合も拾う
    assert classify_wedge(INF, 1.50, 9.0, 2.0) == WEDGE_PINCHED


def test_unknown_type():
    """壁も他車も遠いのに動けない＝不明型（race197 型・実測 24%）。

    **対処が分かっていない**ので従来どおり後退させる。ログに残して母数を貯めるのが目的。
    """
    assert classify_wedge(INF, 1.50, 9.0, INF) == WEDGE_UNKNOWN


def test_missing_wall_information_does_not_crash():
    """SDF が無い構成でも判定は落ちない（壁が不明なら壁型とは言わない）。"""
    assert classify_wedge(INF, None, 9.0, INF) == WEDGE_UNKNOWN
    assert classify_wedge(INF, None, 1.0, 1.0) == WEDGE_PINCHED


def test_thresholds_are_tunable():
    """閾値を動かせること（つまみが死んでいないことの陽性対照）。"""
    assert classify_wedge(INF, 0.60, 9.0, INF, wall_m=0.5) == WEDGE_UNKNOWN
    assert classify_wedge(INF, 0.60, 9.0, INF, wall_m=1.0) == WEDGE_WALL


def test_corner_geometry_reaches_the_corners():
    """★壁距離は**車体 4 隅**で測ること（2026-09-10 の修正）。

    `disc_wall_dist` は中心線上の 3 ディスク（`X + dx*cos`）で、**横オフセットが無い**。
    平行な壁に真っ直ぐ向かい合っているだけなら差は小さいが（実測 0.54 対 0.50）、
    **車体が斜めを向くと隅が大きく張り出す**——楔はまさにその姿勢である。
    実測（duel4 32 レース）で型の比率が壁 65%（4 隅・占有格子）→ 21%（中心線）に潰れていた。
    """
    import math
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import (
        MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)
    n = 60
    x = np.arange(n, dtype=float)
    y = np.zeros(n)
    ref = ReferenceArrays(x, y, np.zeros(n), np.zeros(n), x.copy(),
                          np.full(n, 3.0), np.full(n, -3.0),
                          _NearestWaypointGrid(x, y, 0.25))
    m = MPPI(MPPIConfig(seed=0), ref)
    # y > 1.0 が壁の距離場（0.1 m 格子）
    res, ox, oy, w, h = 0.1, 0.0, -5.0, 600, 100
    occ = np.ones((h, w), dtype=np.uint8)
    for r in range(h):
        if oy + ((h - 1) - r) * res > 1.0:
            occ[r, :] = 0
    m.set_sdf(occ, res, ox, oy)

    X, Y = np.array([10.0]), np.array([0.0])
    # ① 真っ直ぐ: 差は小さい（ディスク版でも見落とさない）
    P0 = np.array([0.0])
    assert abs(float(m.corner_wall_dist(X, Y, P0)[0])
               - float(m.disc_wall_dist(X, Y, P0)[0])) < 0.15

    # ② ★斜め（楔の姿勢）: 隅が大きく張り出し、ディスク版は見落とす
    P1 = np.array([0.3])
    corner = float(m.corner_wall_dist(X, Y, P1)[0])
    disc = float(m.disc_wall_dist(X, Y, P1)[0])
    assert corner < disc - 0.15, (
        f"斜めのときに隅が近く出ていない: 隅{corner:.2f} ディスク{disc:.2f}。"
        "中心線で測ると楔の姿勢で壁を見落とす")
    assert corner < 0.2, f"隅は壁のすぐ手前のはず: {corner:.2f}m"
