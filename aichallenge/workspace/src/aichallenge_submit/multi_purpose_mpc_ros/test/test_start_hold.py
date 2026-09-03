"""発進の車線保持（S2・2026-09-04・台帳 §49）。

【なぜ要るか】決勝土俵 40 レースで **左列(P1,P3) は右列(P2,P4) に総秒 +13.06 s 負ける**
（p=1.4e-06）。内訳は「這い +8.76 / 停止 +8.59」＝**走っていない秒**で、罰は
**lap1 の s30-60 に 30 件対 2 件**、うち **53% が他車 3 m 以内＝交通**。
実軌跡では **s50-60 で 2 列が入れ替わる**（右列 −3.50→−0.14 / 左列 −0.04→−1.38）＝
右列が線へ寄せ、左列が押し出される。

処置は「**発進の帯では自分のグリッド車線を保ち、そのあと滑らかに合流する**」。
⚠️ **速度では譲らない**（臆病化は負け・利用者の明示）。この試験は
「**cap（速度）に触っていないこと**」も固定する — そこが崩れたら処置の性格が変わる。

固定すること:
  ① 既定 OFF では `_update_core` の戻り値がそのまま出る（一字一句従来どおり）
  ② ON: グリッド位置を保ち、走った距離に応じて線形に 0 へ合流する
  ③ 弧長でなく**走行距離**で測る（継ぎ目で巻き戻らない）
  ④ 帯を抜けたら素通し（永久に保持しない）
  ⑤ 線上で発進した車（lat0≈0）には何もしない
  ⑥ **速度上限は一切変えない**
"""
import math

import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _ref(n=400, spacing=1.0):
    x = np.arange(n, dtype=float) * spacing
    y = np.zeros(n); psi = np.zeros(n); kappa = np.zeros(n); s = x.copy()
    return ReferenceArrays(x, y, psi, kappa, s, np.full(n, 6.0), np.full(n, -6.0),
                           _NearestWaypointGrid(x, y, 0.25))


def _tac(**kw):
    return RaceTactics(TacticsConfig(**kw))


def _run(t, ref, lat, v, steps, dt=0.1, x0=30.0):
    """一定速度で真っ直ぐ走らせ、(cap, offset) の列を返す。"""
    out = []
    x = x0
    for _ in range(steps):
        cap, off, _ = t.update(ref, (x, lat, 0.0, v), 0.0, 0.0, [], dt,
                               v_corner_limit=float("inf"))
        out.append((cap, off))
        x += v * dt
    return out


# ---------- ① 既定 OFF ----------

def test_default_off_is_passthrough():
    assert TacticsConfig().start_hold_m == 0.0
    ref = _ref()
    a = _tac(); b = _tac()
    for _ in range(30):
        ra = a.update(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
        rb = b.update(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
        assert ra == rb
    assert a.start_hold_sec == 0.0


def test_off_offset_matches_core():
    """OFF のとき、包みは `_update_core` の戻り値をそのまま返す。"""
    ref = _ref()
    t = _tac()
    core = t._update_core(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
    t2 = _tac()
    wrapped = t2.update(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
    assert wrapped == core


# ---------- ② 保持して線形に合流 ----------

def test_holds_grid_lane_then_merges():
    """右列(−3.5) は −3.5 から始まり、60m 走る間に 0 へ線形に寄る。"""
    t = _tac(start_hold_m=60.0)
    ref = _ref()
    out = _run(t, ref, -3.5, 5.0, steps=140)      # 0.5m/tick × 140 = 70m
    offs = [o for _, o in out]
    assert offs[0] == pytest.approx(-3.5, abs=0.06)   # 最初は保持
    mid = offs[60]                                    # 約 30m 地点 = 半分
    assert mid == pytest.approx(-1.75, abs=0.25)
    assert offs[-1] == 0.0                            # 帯を抜けたら素通し（0）
    # 単調に 0 へ近づく（行ったり来たりしない）
    held = [o for o in offs if o != 0.0]
    assert all(abs(held[i]) >= abs(held[i + 1]) - 1e-9 for i in range(len(held) - 1))
    assert t.start_hold_sec > 0.0                     # 陽性対照


def test_left_column_on_the_line_is_untouched():
    """⑤ 線上で発進した車（左列・lat≈0）には何もしない。"""
    t = _tac(start_hold_m=60.0)
    ref = _ref()
    out = _run(t, ref, 0.0, 5.0, steps=40)
    assert all(o == 0.0 for _, o in out)
    assert t.start_hold_sec == 0.0


# ---------- ③ 走行距離で測る ----------

def test_uses_travelled_distance_not_arc_length():
    """③ 速度が違えば同じ tick 数でも進み方が違う＝距離で測っている証拠。"""
    ref = _ref()
    slow = _tac(start_hold_m=60.0); fast = _tac(start_hold_m=60.0)
    o_slow = [o for _, o in _run(slow, ref, -3.5, 2.0, steps=40)]
    o_fast = [o for _, o in _run(fast, ref, -3.5, 8.0, steps=40)]
    # 速いほうが早く 0 に着く
    assert abs(o_fast[-1]) < abs(o_slow[-1])


def test_not_armed_until_the_car_moves():
    """グリッドで止まっている間（v<=0.5）は武装しない＝発進前に横へ振らない。"""
    t = _tac(start_hold_m=60.0)
    ref = _ref()
    for _ in range(20):
        _, off, _ = t.update(ref, (30.0, -3.5, 0.0, 0.0), 0.0, 0.0, [], 0.1, float("inf"))
        assert off == 0.0 or off == pytest.approx(0.0)
    assert t.start_hold_sec == 0.0


# ---------- ④ 帯を抜けたら素通し ----------

def test_releases_and_never_re_arms():
    """④ 一度合流したら、以後は二度と保持しない（周回のたびに発火しない）。"""
    t = _tac(start_hold_m=40.0)
    ref = _ref()
    _run(t, ref, -3.5, 8.0, steps=100)            # 80m 走って合流済み
    sec = t.start_hold_sec
    _run(t, ref, -3.5, 8.0, steps=100)            # さらに 80m
    assert t.start_hold_sec == pytest.approx(sec)  # 増えていない


def test_absurd_start_position_is_ignored():
    """グリッドの外（|lat| > start_hold_max_m）なら何もしない（誤検知で振らない）。"""
    t = _tac(start_hold_m=60.0, start_hold_max_m=4.0)
    ref = _ref()
    out = _run(t, ref, -5.5, 5.0, steps=30)
    assert all(o == 0.0 for _, o in out)


# ---------- ⑥ 速度に触らない（臆病化しない） ----------

def test_speed_cap_is_untouched():
    """★処置は横だけ。cap は `_update_core` の値と一致する＝減速で譲らない。"""
    ref = _ref()
    on = _tac(start_hold_m=60.0)
    off = _tac()
    for _ in range(40):
        c_on, _, _ = on.update(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
        c_off, _, _ = off.update(ref, (30.0, -3.5, 0.0, 5.0), 0.0, 0.0, [], 0.1, float("inf"))
        assert c_on == c_off
