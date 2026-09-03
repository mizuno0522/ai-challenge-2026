"""後退の後方確認（2026-09-03・台帳 §41）。

【なぜ要るか】運営アナウンスで **後退して接触すると CRASH(P1)** になった。
それまで我々は後方を一度も見ていない（`stuck_recovery._blocked_by_rival` は
`0.0 < lon` ＝前方だけ・実測でも「後退 59 回で後方の空きへ向かったのは 0%」）。

【この試験が固定すること】3 つある。順に、
  ① 既定 OFF では**一字一句従来どおり**（`_rear_allowed_dist` が None を返す）
  ② ON でも**後方が空いていれば従来どおり**（＝臆病化しない・これが主指標と同格）
  ③ ON で後方に車が居るときだけ、**当たる手前（中心間 1.85m）までに切り詰める**

⚠️ ③ の値を「0 にする」実装にしてはいけない。0 は凍結＝楔の作り方そのもの
   （[[escape_forward_gate_latches_with_heading_abort]]）。下がれる余地が
   ESCAPE_REAR_MIN_M も無いときは**前進へ振り替える**（`_escape_direction` を +1 に）。

⚠️ ホストには ROS が無いので最小スタブを置く（`test_escape_reverse_dir.py` と同じ手口）。
"""
import math
import sys
import types

import pytest

for _name in ("rclpy", "rclpy.time", "std_msgs", "std_msgs.msg",
              "autoware_auto_control_msgs", "autoware_auto_control_msgs.msg",
              "autoware_auto_vehicle_msgs", "autoware_auto_vehicle_msgs.msg",
              "geometry_msgs", "geometry_msgs.msg"):
    sys.modules.setdefault(_name, types.ModuleType(_name))
for _mod, _attrs in (("std_msgs.msg", ("Bool", "Float32MultiArray")),
                     ("autoware_auto_control_msgs.msg", ("AckermannControlCommand",)),
                     ("autoware_auto_vehicle_msgs.msg", ("GearCommand",)),
                     ("geometry_msgs.msg", ("Pose2D",))):
    for _a in _attrs:
        setattr(sys.modules[_mod], _a, type(_a, (), {}))

from multi_purpose_mpc_ros.core.escape_executor import EscapeExecutorMixin  # noqa: E402

M = EscapeExecutorMixin


class _Pose:
    def __init__(self, x=0.0, y=0.0, theta=0.0):
        self.x, self.y, self.theta = x, y, theta


def _ex(rivals, guard=M.ESCAPE_REAR_GUARD_M):
    """判定メソッドだけを持つ最小のインスタンス（Node を作らない）。"""
    ex = types.SimpleNamespace(
        _rivals=rivals,
        ESCAPE_REAR_GUARD_M=guard,
        REAR_CONTACT_M=M.REAR_CONTACT_M,
        REAR_LAT_M=M.REAR_LAT_M,
        ESCAPE_REAR_MIN_M=M.ESCAPE_REAR_MIN_M,
    )
    ex._rear_gap = types.MethodType(M._rear_gap, ex)
    ex._rear_allowed_dist = types.MethodType(M._rear_allowed_dist, ex)
    return ex


# ---------- ① 既定 OFF ----------

def test_default_is_off():
    """既定 0.0 ＝ どんな配置でも None（従来と完全に同一）。"""
    assert M.ESCAPE_REAR_GUARD_M == 0.0
    ex = _ex([(-2.0, 0.0)])                       # 真後ろ 2.0m に車が居ても
    assert ex._rear_allowed_dist(_Pose()) is None


# ---------- ② ON でも後方が空いていれば従来どおり ----------

def test_on_but_rear_clear_is_unrestricted():
    """後方に誰も居ない → None ＝ 距離を切り詰めない（臆病化しない）。"""
    ex = _ex([], guard=4.0)
    assert ex._rear_allowed_dist(_Pose()) is None


def test_rival_ahead_is_ignored():
    """前方の車は後退の障害ではない（lon>=0 は除外）。"""
    ex = _ex([(+2.0, 0.0)], guard=4.0)
    assert ex._rear_gap(_Pose()) is None
    assert ex._rear_allowed_dist(_Pose()) is None


def test_rival_beside_is_ignored():
    """横に外れた車は後退の障害ではない（|lat| > REAR_LAT_M）。"""
    ex = _ex([(-2.0, 2.0)], guard=4.0)            # 後ろ 2m・横 2.0m（>1.3）
    assert ex._rear_gap(_Pose()) is None


def test_rival_beyond_guard_is_ignored():
    """観測半径の外は見ない。"""
    ex = _ex([(-5.0, 0.0)], guard=4.0)
    assert ex._rear_gap(_Pose()) is None


# ---------- ③ 後方に車が居るときだけ切り詰める ----------

def test_clips_to_contact_distance():
    """真後ろ 3.0m → 許す後退は 3.0 − 1.85 = 1.15m。"""
    ex = _ex([(-3.0, 0.0)], guard=4.0)
    assert math.isclose(ex._rear_gap(_Pose()), 3.0, abs_tol=1e-9)
    assert math.isclose(ex._rear_allowed_dist(_Pose()), 3.0 - M.REAR_CONTACT_M,
                        abs_tol=1e-9)


def test_never_negative():
    """既に接触距離の内側なら 0（負にはしない）。"""
    ex = _ex([(-1.2, 0.0)], guard=4.0)
    assert ex._rear_allowed_dist(_Pose()) == 0.0


def test_nearest_rival_wins():
    ex = _ex([(-3.5, 0.2), (-2.2, -0.1), (-3.0, 0.0)], guard=4.0)
    assert math.isclose(ex._rear_gap(_Pose()), math.hypot(2.2, 0.1), abs_tol=1e-9)


def test_body_frame_not_world_frame():
    """★横は車体座標で測る（[[lateral_separation_meter_must_be_body_frame]]）。

    車が +90 度を向いていれば「真後ろ」は world の −y。world 座標のまま
    lon/lat を取る実装ならここで落ちる。
    """
    pose = _Pose(0.0, 0.0, math.pi / 2)
    ex = _ex([(0.0, -3.0)], guard=4.0)            # 車体から見て真後ろ 3.0m
    assert math.isclose(ex._rear_gap(pose), 3.0, abs_tol=1e-9)
    # 同じ点でも車が 0 度を向いていれば「真横 3m」＝無視される
    assert _ex([(0.0, -3.0)], guard=4.0)._rear_gap(_Pose()) is None


def test_flip_threshold_is_reachable():
    """★到達不能な閾値を作らない（[[unreachable_thresholds_are_a_pattern]]）。

    前進へ振り替える条件 `rear_d < ESCAPE_REAR_MIN_M` が成立する配置が
    実在すること（＝バンパー同士が近い場面）を固定する。
    """
    ex = _ex([(-2.0, 0.0)], guard=4.0)            # 2.0 − 1.85 = 0.15 < 0.3
    assert ex._rear_allowed_dist(_Pose()) < M.ESCAPE_REAR_MIN_M
    # 一方 3.0m 後ろなら振り替えない（1.15 >= 0.3）＝条件が常真でもない
    assert _ex([(-3.0, 0.0)], guard=4.0)._rear_allowed_dist(_Pose()) >= M.ESCAPE_REAR_MIN_M


def test_missing_rivals_attribute_is_safe():
    """宿主が _rivals を持たない構成（mpc_controller 等）でも落ちない。"""
    ex = types.SimpleNamespace(ESCAPE_REAR_GUARD_M=4.0,
                               REAR_CONTACT_M=M.REAR_CONTACT_M,
                               REAR_LAT_M=M.REAR_LAT_M)
    ex._rear_gap = types.MethodType(M._rear_gap, ex)
    ex._rear_allowed_dist = types.MethodType(M._rear_allowed_dist, ex)
    assert ex._rear_allowed_dist(_Pose()) is None
