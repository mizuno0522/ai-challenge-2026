"""発進の交通型（2026-09-02・台帳 §28・§30）。既定 OFF で一字一句従来どおりを固定する。

実測（32 レース・lap1 壁 124 件）:
  押す側   … 並走回避は発火するのに、目標の側を「線に対する相手の逆」で決めるので、
             自車(-3.5) が相手(-0.2) の右に居ても +0.95（相手をまたいだ先）を書く。
  押される側 … 相手が横 3.4m に居ると probe の lane_halfwidth フィルタで見えず off=0 のまま。
①(abeam_ego_side)  … 目標の側を「自車が今居る側」に限定する
②(abeam_guard_lat) … 横から寄ってくる相手を検知し、線へ戻らず速度で譲る
"""
import math

import numpy as np

from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _straight_ref(n=200, spacing=1.0, ub=6.0, lb=-6.0):
    x = np.arange(n, dtype=float) * spacing
    y = np.zeros(n)
    psi = np.zeros(n)
    kappa = np.zeros(n)
    s = x.copy()
    return ReferenceArrays(x, y, psi, kappa, s, np.full(n, ub), np.full(n, lb),
                           _NearestWaypointGrid(x, y, 0.25))


def _tac(**kw):
    return RaceTactics(TacticsConfig(**kw))


# ---------- ① 側の限定（_overlap_probe） ----------

def test_probe_legacy_crosses_rival():
    """既定 OFF: 自車(-3.5)・相手(-0.2) で side=+1（相手をまたぐ目標）＝§28.4 の再現。"""
    t = _tac(overlap_active_m=3.0)
    ref = _straight_ref()
    pr = t._overlap_probe(ref, ego_wp=50, ego_s=50.0, ego_lat=-3.5,
                          rivals=[(52.0, -0.2, 2.5, 0.0)], total_s=200.0)
    assert pr is not None
    want = pr[0]
    assert want > 0.0                       # 相手(-0.2)の左＝自車から見て相手の向こう側
    assert (want - (-0.2)) * (-3.5 - (-0.2)) < 0.0   # 目標と自車が相手を挟む＝またぐ
    assert not t._abeam_side_fixed


def test_probe_ego_side_stays_on_our_side():
    """① ON: 同じ場面で side が自車の側（右）になり、相手をまたがない。"""
    t = _tac(overlap_active_m=3.0, abeam_ego_side=True)
    ref = _straight_ref()
    pr = t._overlap_probe(ref, ego_wp=50, ego_s=50.0, ego_lat=-3.5,
                          rivals=[(52.0, -0.2, 2.5, 0.0)], total_s=200.0)
    assert pr is not None
    want, need = pr[0], pr[1]
    assert want < 0.0                       # 自車の側
    assert (want - (-0.2)) * (-3.5 - (-0.2)) > 0.0   # またがない
    # 同側なので required_offset は clearance+|lat| を要求＝設計分離は保たれる
    assert need >= t.cfg.pass_clearance
    assert t._abeam_side_fixed


def test_probe_ego_side_noop_when_already_legacy_side():
    """① ON でも、自車が legacy と同じ側に居るなら何も変わらない（発火フラグも立たない）。"""
    ref = _straight_ref()
    a = _tac(overlap_active_m=3.0)
    b = _tac(overlap_active_m=3.0, abeam_ego_side=True)
    pa = a._overlap_probe(ref, 50, 50.0, +1.2, [(52.0, -0.2, 2.5, 0.0)], 200.0)
    pb = b._overlap_probe(ref, 50, 50.0, +1.2, [(52.0, -0.2, 2.5, 0.0)], 200.0)
    assert pa == pb
    assert not b._abeam_side_fixed


# ---------- ② 検知＋譲り（_abeam_threat） ----------

def test_threat_detects_closing_rival_outside_legacy_window():
    """横 3.3m（legacy では不可視）から 0.9m/s で寄ってくる相手を検知する＝§28.7 の場面。"""
    t = _tac(abeam_guard_lat=4.0, abeam_close_rate=0.5)
    ref = _straight_ref()
    # 相手: 1.9m 前・横 -3.3、速度 (2.5, +0.9) ＝ 縦 2.5 で自車側（左向き +y）へ 0.9
    thr = t._abeam_threat(ref, ego_s=50.0, ego_lat=0.0,
                          rivals=[(51.9, -3.3, 2.5, 0.9)], total_s=200.0)
    assert thr is not None
    cap, g, rate = thr
    assert math.isclose(rate, 0.9, abs_tol=1e-6)
    assert math.isclose(cap, 2.0, abs_tol=1e-6)      # v_along 2.5 - 0.5
    assert cap >= t.cfg.abeam_yield_floor


def test_threat_ignores_parallel_and_departing():
    t = _tac(abeam_guard_lat=4.0, abeam_close_rate=0.5)
    ref = _straight_ref()
    # 並走（横速度 0）と、離れていく相手（-0.9）は無視
    assert t._abeam_threat(ref, 50.0, 0.0, [(51.9, -3.3, 2.5, 0.0)], 200.0) is None
    assert t._abeam_threat(ref, 50.0, 0.0, [(51.9, -3.3, 2.5, -0.9)], 200.0) is None
    # 縦に遠い相手（|ds|>overlap_active_m）も無視
    assert t._abeam_threat(ref, 50.0, 0.0, [(58.0, -3.3, 2.5, 0.9)], 200.0) is None
    # 横に遠すぎ（>guard_lat）も無視
    assert t._abeam_threat(ref, 50.0, 0.0, [(51.9, -5.0, 2.5, 0.9)], 200.0) is None


def test_threat_floor_prevents_stopping():
    """cap の下限＝止まらない（罰速度を作らない・ESCAPE_HOLD の教訓）。"""
    t = _tac(abeam_guard_lat=4.0, abeam_close_rate=0.5, abeam_yield_floor=1.2)
    ref = _straight_ref()
    thr = t._abeam_threat(ref, 50.0, 0.0, [(51.9, -3.3, 0.6, 0.9)], 200.0)
    assert thr is not None
    assert math.isclose(thr[0], 1.2, abs_tol=1e-6)   # v_along 0.6-0.5=0.1 < floor


# ---------- update() 経由（指令に落ちること・既定 OFF の不変性） ----------

def _step(t, ref, ego, rivals, dt=0.1, n=1):
    out = None
    for _ in range(n):
        out = t.update(ref, ego, 0.0, 0.0, rivals, dt, v_corner_limit=float("inf"))
    return out


def test_update_yields_when_guard_on():
    t = _tac(abeam_guard_lat=4.0, abeam_close_rate=0.5, overlap_active_m=3.0)
    ref = _straight_ref()
    ego = (50.0, 0.0, 0.0, 2.45)
    cap, off, diag = _step(t, ref, ego, [(51.9, -3.3, 2.5, 0.9)], n=5)
    assert cap < float("inf") and cap <= 2.0 + 1e-6
    assert "譲り" in diag
    assert t.abeam_yield_sec > 0.0


def test_update_window_disarms_after_deadline():
    t = _tac(abeam_guard_lat=4.0, abeam_close_rate=0.5, abeam_window_sec=1.0,
             overlap_active_m=3.0)
    ref = _straight_ref()
    ego = (50.0, 0.0, 0.0, 2.45)
    _step(t, ref, ego, [(51.9, -3.3, 2.5, 0.9)], dt=0.4, n=2)   # _clock=0.8 → 武装
    armed = t.abeam_yield_sec
    assert armed > 0.0
    _step(t, ref, ego, [(51.9, -3.3, 2.5, 0.9)], dt=0.4, n=3)   # _clock>1.0 → 解除
    assert math.isclose(t.abeam_yield_sec, armed + 0.4, abs_tol=1e-6) or \
        t.abeam_yield_sec <= armed + 0.4 + 1e-9                  # 境界の1tickだけ許容


def test_default_off_identical_command():
    """全つまみ既定＝譲りも側修正も発火せず、従来と同じ指令列。"""
    ref = _straight_ref()
    a = _tac(overlap_active_m=3.0)
    b = _tac(overlap_active_m=3.0)   # 同一設定の対照（決定的であることも同時に確認）
    ego = (50.0, 0.0, 0.0, 2.45)
    rv = [(51.9, -3.3, 2.5, 0.9)]
    for _ in range(10):
        ra = a.update(ref, ego, 0.0, 0.0, rv, 0.1, float("inf"))
        rb = b.update(ref, ego, 0.0, 0.0, rv, 0.1, float("inf"))
        assert ra[0] == rb[0] and ra[1] == rb[1]
    assert a.abeam_yield_sec == 0.0 and a.abeam_side_sec == 0.0
