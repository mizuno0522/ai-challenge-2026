"""V2X の伝送遅延補償（2026-09-03・台帳 §0.4c-3）。

【なぜ要るか】運営が V2X に **100-200ms の伝送遅延**を入れた。我々の `_on_v2x` は
**受信時刻**で位置を差分して速度を作っているので、影響が 2 つ出る:

  ① 位置が古い（一定遅延ぶん）… 8 m/s なら **0.8-1.6 m** ずれる。
     我々のカプセル margin は 0.35-2.0 m なので**同じ桁＝無視できない**。
  ② 遅延のばらつき … 受信間隔が実際の観測間隔と食い違い、**速度に偽の加減速**が乗る。

メッセージは観測時刻を持っている（`std_msgs/Header header  # 観測時刻 (stamp)`）ので、
dt を stamp の差で取り（②が消える）、位置を `(now − stamp)` ぶん外挿する（①が消える）。

⚠️ **既定 0.0 ＝ OFF** で従来と一字一句同じであることを固定するのがこの試験の第一の役目。
⚠️ 帳簿に残すのは**観測されたままの位置**（外挿した点を次の差分に使うと速度が自己増幅する）。
"""
import math
import sys
import types
from dataclasses import dataclass, field
from typing import List

import pytest

from multi_purpose_mpc_ros.core import v2x_latency


@dataclass
class _Stamp:
    sec: int = 0
    nanosec: int = 0


@dataclass
class _Header:
    stamp: _Stamp = field(default_factory=_Stamp)


@dataclass
class _Point:
    x: float = 0.0
    y: float = 0.0


@dataclass
class _Veh:
    vehicle_id: str
    position: _Point
    header: _Header = field(default_factory=_Header)


@dataclass
class _Arr:
    vehicles: List[_Veh]
    header: _Header = field(default_factory=_Header)


def _msg(t_obs, pts, per_vehicle=True):
    """観測時刻 t_obs で pts = {id: (x, y)} を観測したメッセージ。"""
    st = _Stamp(int(t_obs), int(round((t_obs % 1.0) * 1e9)))
    vs = [_Veh(k, _Point(*xy), _Header(st if per_vehicle else _Stamp()))
          for k, xy in pts.items()]
    return _Arr(vs, _Header(_Stamp() if per_vehicle else st))


class _Ctl:
    """`_on_v2x` の本体を写した最小の器 — ではなく、**実コードと同じ手順**を
    `core.v2x_latency.resolve` の上に組んだもの。判定したいのは resolve の振る舞いと、
    それを使った差分・外挿・帳簿の 3 点で、そこは宿主に依らない。
    """

    def __init__(self, comp, ego_id="ego"):
        self.comp = comp
        self.ego_id = ego_id
        self.lag = 0.0
        self.prev = {}
        self.vel = {}
        self.rivals = []

    def feed(self, recv_t, msg):
        obs_t, self.lag, extra = v2x_latency.resolve(msg, recv_t, self.comp)
        out = []
        for v in msg.vehicles:
            vid = v.vehicle_id
            x, y = float(v.position.x), float(v.position.y)
            if vid == self.ego_id:
                continue
            vx = vy = 0.0
            prev = self.prev.get(vid)
            if prev is not None:
                dt = obs_t - prev[2]
                if 1e-3 < dt < 1.0 and math.hypot(x - prev[0], y - prev[1]) < 5.0:
                    vx, vy = (x - prev[0]) / dt, (y - prev[1]) / dt
                else:
                    vx, vy = self.vel.get(vid, (0.0, 0.0))
            ovx, ovy = self.vel.get(vid, (vx, vy))
            vx, vy = 0.5 * ovx + 0.5 * vx, 0.5 * ovy + 0.5 * vy
            self.vel[vid] = (vx, vy)
            self.prev[vid] = (x, y, obs_t)          # ★観測されたままの位置
            out.append((x + vx * extra, y + vy * extra, vx, vy))
        self.rivals = out
        return out


def _ctl(comp, ego_id="ego"):
    return _Ctl(comp, ego_id)


def _feed(c, recv_t, obs_t, pts, **kw):
    return c.feed(recv_t, _msg(obs_t, pts, **kw))


# ---------- ① 既定 OFF ----------

def test_off_uses_receive_time_and_does_not_extrapolate():
    """OFF: 受信時刻で差分し、位置は観測値そのまま（＝従来の挙動）。"""
    c = _ctl(0.0)
    _feed(c, 10.0, 9.85, {"a": (0.0, 0.0)})
    r = _feed(c, 10.1, 9.95, {"a": (0.8, 0.0)})      # 受信間隔 0.1s
    assert len(r) == 1
    x, y, vx, vy = r[0]
    # 受信時刻の差 0.1s で 0.8m → 8 m/s（平滑で半分になる: 0.5*0 + 0.5*8）
    assert math.isclose(vx, 4.0, abs_tol=1e-6)
    assert math.isclose(x, 0.8, abs_tol=1e-9)        # 外挿していない
    assert c.lag == 0.0


# ---------- ② stamp を使えば受信ジッタが速度を汚さない ----------

def test_on_uses_stamp_so_jitter_does_not_corrupt_speed():
    """観測は 0.1s 間隔だが受信は 0.05s 間隔（ジッタ）。stamp を使えば速度は正しい。"""
    c = _ctl(0.3)
    _feed(c, 10.00, 9.80, {"a": (0.0, 0.0)})
    r = _feed(c, 10.05, 9.90, {"a": (0.8, 0.0)})     # 受信 0.05s / 観測 0.10s
    vx = r[0][2]
    assert math.isclose(vx, 4.0, abs_tol=1e-6)       # 8 m/s の平滑後 = 4.0
    # 受信時刻で差分していたら 0.8/0.05 = 16 → 平滑 8.0 になる
    assert not math.isclose(vx, 8.0, abs_tol=1e-6)


# ---------- ③ 遅延ぶん外挿して現在位置に直す ----------

def test_on_extrapolates_by_measured_lag():
    """遅延 0.15s・速度 8 m/s → 位置は観測値より 1.2m 先へ。"""
    c = _ctl(0.3)
    _feed(c, 10.00, 9.85, {"a": (0.0, 0.0)})
    c.vel["a"] = (8.0, 0.0)                     # 平滑を効かせず素の 8 m/s から
    r = _feed(c, 10.10, 9.95, {"a": (0.8, 0.0)})
    x, y, vx, vy = r[0]
    assert math.isclose(c.lag, 0.15, abs_tol=1e-6)
    assert math.isclose(x, 0.8 + vx * 0.15, abs_tol=1e-6)
    assert x > 0.8                                    # 前へ出ている


def test_extrapolation_is_capped():
    """stamp が壊れて大昔でも、外挿は上限で頭打ち（暴走しない）。"""
    c = _ctl(0.2)
    _feed(c, 100.0, 9.85, {"a": (0.0, 0.0)})
    c.vel["a"] = (8.0, 0.0)
    r = _feed(c, 100.1, 9.95, {"a": (0.8, 0.0)})
    x, vx = r[0][0], r[0][2]
    assert math.isclose(x, 0.8 + vx * 0.2, abs_tol=1e-6)   # 90 秒ではなく 0.2 秒ぶん


def test_ledger_keeps_raw_position_not_extrapolated():
    """★外挿した点を次の差分に使わない（使うと速度が自己増幅する）。"""
    c = _ctl(0.3)
    _feed(c, 10.00, 9.85, {"a": (0.0, 0.0)})
    assert math.isclose(c.prev["a"][0], 0.0, abs_tol=1e-9)
    c.vel["a"] = (8.0, 0.0)
    _feed(c, 10.10, 9.95, {"a": (0.8, 0.0)})
    assert math.isclose(c.prev["a"][0], 0.8, abs_tol=1e-9)   # 外挿後ではない


# ---------- ④ stamp が無い/壊れているときは補償しない ----------

def test_missing_stamp_falls_back_to_receive_time():
    """stamp が未設定（0）なら None 扱い → 受信時刻へ落ちる＝従来どおり。"""
    assert v2x_latency.observation_time(_Arr([_Veh("a", _Point())])) is None
    c = _ctl(0.3)
    c.feed(10.0, _Arr([_Veh("a", _Point(0.0, 0.0))]))
    assert c.lag == 0.0                         # 遅延 0 ＝ 外挿も 0


def test_array_header_used_when_per_vehicle_missing():
    c = _ctl(0.3)
    _feed(c, 10.0, 9.9, {"a": (0.0, 0.0)}, per_vehicle=False)
    assert math.isclose(c.lag, 0.1, abs_tol=1e-6)


def test_ego_is_still_excluded():
    c = _ctl(0.3, ego_id="ego")
    r = _feed(c, 10.0, 9.9, {"ego": (0.0, 0.0), "a": (5.0, 0.0)})
    assert len(r) == 1
