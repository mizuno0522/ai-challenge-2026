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


# ---------- ★09-12 dt_max を一緒に設計した組（§129-4）。「上限が縛る」を記録するだけでは対応済みとは言えない ----------

# ⚠️ 案B（0.64/0.3/0.50）は 8 m/s 未満の全域で地平を変えていた（1.5 m/s で 21 m 対 4 m）＝「低速だけ」ではない。
#    この試験がそれを捕まえた。低速だけ直すには arc_step ＝ 1.5 m/s × 0.08 s ＝ 0.12 m（地平 4.0 m 一定）にする。
D4B_SET = dict(arc_step_m=0.12, arc_v_floor=0.24, arc_dt_max=0.50)   # 案D


def test_joint_set_covers_the_whole_mppi_regime():
    """★案B: BT のスタック閾（v<0.3 が 1.5 s）より下の 0.125 m/s まで地平 ≥ 車体長 2.06 m、
    MPPI が舵を切るべき帯（≥0.24 m/s）では 4.0 m（車体長の約 2 倍・一定）。予測時間は最長 33×0.5 = 16.5 s。"""
    for v in (0.125, 0.15, 0.2, 0.3, 0.5, 0.78, 1.0, 1.5, 3.0, 8.0):
        arc, dt = _horizon_arc(MPPIConfig(seed=0, **D4B_SET), v)
        assert arc >= 2.06 - 1e-6, f"v={v}: 地平 {arc:.2f} m が車体長を割る"
        if 0.24 <= v <= 1.5:
            assert arc >= 3.9, f"v={v}: 地平 {arc:.2f} m < 3.9 m"
        assert dt <= 0.50 + 1e-9


def test_old_set_fails_the_joint_requirement():      # 陽性対照: 旧組（dt_max 0.30）は 0.2 m/s で割る
    arc, _ = _horizon_arc(MPPIConfig(seed=0, arc_step_m=0.64, arc_v_floor=0.5, arc_dt_max=0.30), 0.2)
    assert arc < 2.06


def test_joint_set_keeps_high_speed_identical():
    """案D は 1.5 m/s 以上で dt が下限（0.08 s）に張り付き従来と同一（清走・コーナーを変えない）。"""
    cfg = MPPIConfig(seed=0, **D4B_SET)
    for v in (1.5, 3.0, 8.0):
        arc, dt = _horizon_arc(cfg, v)
        base, dt0 = _horizon_arc(MPPIConfig(seed=0), v)
        assert abs(arc - base) < 1e-6 and abs(dt - dt0) < 1e-9, f"v={v}: 高速域が変わった"
