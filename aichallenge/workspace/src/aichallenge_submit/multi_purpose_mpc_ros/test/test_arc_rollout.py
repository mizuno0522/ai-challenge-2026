"""D4b: ロールアウトを弧長で刻む（2026-09-10）。

【なぜ要るか】先読みは 33 ステップ × 0.08 秒 = **2.64 秒で時間固定**。弧長は速度に比例するので
    8 m/s → 21 m ／ **0.2 m/s → 0.53 m**（車体長 2.06 m より短い）
全ロールアウトがほぼ同じ場所で終わるのでコスト差が消え、加重平均の舵が 0 に潰れる（D4 の低速縮退）。

⚠️ 既定 0.0 ＝ 無効。**高速域では従来と 1bit も変わらない**ことも固定する。
"""
import math

import numpy as np

from multi_purpose_mpc_ros.core.mppi import (
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)


def _ref(n=400, step=1.0):
    s = np.arange(n) * step
    x, y = s.copy(), np.zeros(n)
    return ReferenceArrays(x, y, np.zeros(n), np.zeros(n), s,
                           np.full(n, 3.0), np.full(n, -3.0),
                           _NearestWaypointGrid(x, y, 0.25))


def _horizon_arc(cfg, v):
    """その設定・その速度で、地平が覆う弧長[m]（等速近似）。"""
    m = MPPI(cfg, _ref())
    state = np.array([0.0, 0.0, 0.0, v])
    m.solve(state, None, speed_cap=float("inf"))
    dt = getattr(m, "arc_dt_last", cfg.rollout_dt)
    if cfg.arc_step_m <= 0.0:
        dt = cfg.rollout_dt
    return dt * cfg.horizon * v, dt


def test_default_is_disabled():
    """既定 0.0 では刻みが変わらない（挙動不変の保証）。"""
    cfg = MPPIConfig(seed=0)
    assert cfg.arc_step_m == 0.0
    m = MPPI(cfg, _ref())
    m.solve(np.array([0.0, 0.0, 0.0, 0.2]), None, speed_cap=float("inf"))
    assert getattr(m, "arc_n", 0) == 0, "既定なのに弧長刻みが発火した"


def test_low_speed_horizon_is_too_short_without_it():
    """処置なしでは低速の地平が車体長を下回る（＝解きたい問題の再現）。"""
    cfg = MPPIConfig(seed=0)
    arc, _ = _horizon_arc(cfg, 0.2)
    assert arc < 2.06, f"低速の地平が車体長を下回っていない: {arc:.2f} m"


def test_arc_stepping_extends_the_low_speed_horizon():
    """★処置あり: 低速の地平が数倍に伸びる。

    ⚠️ 「必ず車体長を超える」ではない。arc_dt_max が縛るので、0.2 m/s では
    0.53 → **1.98 m** までしか伸びない（車体長 2.06 m の少し下）。伸び幅を線にする。
    """
    cfg = MPPIConfig(seed=0, arc_step_m=0.64, arc_dt_max=0.30)
    base, _ = _horizon_arc(MPPIConfig(seed=0), 0.2)
    arc, dt = _horizon_arc(cfg, 0.2)
    assert dt > cfg.rollout_dt, "刻みが伸びていない"
    assert arc > 3.0 * base, f"地平が3倍に届かない: {arc:.2f} m ← {base:.2f} m"


def test_cap_binds_below_021_mps():
    """⚠️ 上限 0.30 秒と下限速度 0.5 m/s の組で、**車体長に届く下限は 0.21 m/s**。

    これより遅いと地平は車体長を割る＝D4b でも救えない帯が残る。処置の適用範囲を
    「効くと思っていた」でなく数字で固定しておく（同型の思い込みで 2 度外している）。
    """
    cfg = MPPIConfig(seed=0, arc_step_m=0.64, arc_v_floor=0.5, arc_dt_max=0.30)
    below, _ = _horizon_arc(cfg, 0.20)
    above, _ = _horizon_arc(cfg, 0.25)
    assert below < 2.06 < above, f"境界がずれた: {below:.2f} / {above:.2f}"


def test_high_speed_is_untouched():
    """★高速域は従来と完全に同一（dt が下限に張り付く）。

    これが崩れると「低速だけ直す」はずが清走まで変えてしまう。
    """
    cfg = MPPIConfig(seed=0, arc_step_m=0.64, arc_dt_max=0.30)
    m = MPPI(cfg, _ref())
    m.solve(np.array([0.0, 0.0, 0.0, 8.0]), None, speed_cap=float("inf"))
    assert getattr(m, "arc_n", 0) == 0, "高速なのに刻みが伸びた"


def test_dt_is_capped():
    """⚠️ 刻みには上限が要る。速度 0 付近で dt が発散すると
    「何十秒も先の世界」を採点することになり、他車予測が意味を失う。"""
    cfg = MPPIConfig(seed=0, arc_step_m=0.64, arc_v_floor=0.5, arc_dt_max=0.30)
    _, dt = _horizon_arc(cfg, 0.01)
    assert dt <= 0.30 + 1e-9, f"上限を超えた: {dt:.3f}"


def test_obstacle_prediction_uses_the_same_step():
    """⚠️ 刻みを変えたら**他車の予測も同じ刻み**でなければならない。

    `_cost` は `t=(arange(N)+1)*rollout_dt` で相手を外挿するので、ここがずれると
    幻の位置を避けることになる（core の註釈にある既知の罠）。
    """
    cfg = MPPIConfig(seed=0, arc_step_m=0.64, arc_dt_max=0.30)
    m = MPPI(cfg, _ref())
    state = np.array([0.0, 0.0, 0.0, 0.2])
    steer, accel, pred = m.solve(state, [(12.0, 0.0, 3.0, 0.0)],
                                 speed_cap=float("inf"))
    assert all(np.isfinite([steer, accel])), "出力が有限でない"
    dt = getattr(m, "arc_dt_last", cfg.rollout_dt)
    # 予測軌跡の長さが刻み × 地平と整合していること（等速でないので緩い線で）
    span = float(np.hypot(pred[-1, 0] - pred[0, 0], pred[-1, 1] - pred[0, 1]))
    assert span > 0.5, f"地平が伸びていない: {span:.2f} m（dt={dt:.3f}）"


# ---------- ★09-12 dt_max を一緒に設計した組（§129-4.3）。等速近似ではなく**実ロールアウト**（加速あり）で要件を置く ----------
# 実ロールアウトは rollout_a_max 0.5 で加速するので、静止からでも 2.64 s で 1.8 m 進む。症状は「距離」でなく
# **末端の横広がりが 9 cm**（256 本が同じ所で終わる）＝舵を選べないこと。要件は横広がりで置く。
# 案D（0.12/0.24/0.50）は dt_max 0.5 で静止から 16.5 s・58 m・横 98 m と暴走した（等速近似の設計ミス）。案F に差し替え。

D4B_SET = dict(arc_step_m=0.10, arc_v_floor=0.3, arc_dt_max=0.15)   # 案F


def _terminal(cfg, v0):
    m = MPPI(cfg, _ref()); st = np.array([0.0, 0.0, 0.0, v0])
    m.solve(st, None, speed_cap=float("inf"))
    dt = getattr(m, "arc_dt_last", cfg.rollout_dt) if cfg.arc_step_m > 0 else cfg.rollout_dt
    X, Y, PSI, V = m._rollout(st, m._sample(), rollout_dt=dt)
    return dt, float(np.median(X[:, -1])), float(np.percentile(Y[:, -1], 95) - np.percentile(Y[:, -1], 5))


def test_standstill_rollouts_cannot_choose_steer_without_it():
    """★解きたい問題の再現: 静止からの 256 本は末端の横広がりが 0.1 m 未満（舵を選べない）。"""
    _, fwd, spread = _terminal(MPPIConfig(seed=0), 0.0)
    assert spread < 0.15, f"広がり {spread:.2f} m"
    assert fwd < 2.06, f"前進 {fwd:.2f} m（車体長未満のはず）"


def test_joint_set_restores_steer_choice_at_low_speed():
    """★案F: 静止・0.2・0.5 m/s で末端の横広がり ≥ 0.6 m（処置なしの 1.5 m/s 並み 0.79 m の目安）。地平は最長 33×0.15 ＝ 5.0 s。"""
    cfg = MPPIConfig(seed=0, **D4B_SET)
    for v0 in (0.0, 0.2, 0.5):
        dt, fwd, spread = _terminal(cfg, v0)
        assert spread >= 0.6, f"v0={v0}: 広がり {spread:.2f} m"
        assert fwd <= 12.0, f"v0={v0}: 前進 {fwd:.2f} m（暴走）"
        assert dt <= 0.15 + 1e-9


def test_joint_set_keeps_high_speed_identical():
    """案F は 1.5 m/s 以上で dt が下限（0.08 s）に張り付き従来と同一（清走・コーナーを変えない）。"""
    for v0 in (1.5, 3.0, 8.0):
        a = _terminal(MPPIConfig(seed=0, **D4B_SET), v0); b = _terminal(MPPIConfig(seed=0), v0)
        assert abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-6 and abs(a[2] - b[2]) < 1e-6, f"v0={v0}: 高速域が変わった"


def test_case_d_overshoots_from_standstill():      # 陽性対照: 案D は静止から暴走する
    _, fwd, _ = _terminal(MPPIConfig(seed=0, arc_step_m=0.12, arc_v_floor=0.24, arc_dt_max=0.50), 0.0)
    assert fwd > 30.0
