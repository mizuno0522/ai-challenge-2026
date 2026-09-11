"""実機のストール保護を避ける「脱出中の見張り」（2026-09-11 §6.6）。

脱出の指令は G（wall_cut）を通らないので、楔で両方向が塞がると後退 3.5 s＋前進 4.0 s の
全部が押し付けになる。動けない秒数で指令 0 にして休み、休み明けは反対方向へ返す。
既定 0.0＝無効（従来と一字一句同じ）を固定し、陽性対照（ON なら切る）も置く。
"""
import sys
import types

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


class _Log:
    def __init__(self): self.lines = []
    def warn(self, s, **k): self.lines.append(s)


def _ex(cut=0.8, rest=2.0, v=0.15, active_dir=-1.0):
    ex = types.SimpleNamespace(
        ESCAPE_STALL_CUT_SEC=cut, ESCAPE_STALL_REST_SEC=rest, ESCAPE_STALL_V_MPS=v,
        _escape_active_direction=active_dir, _escape_direction=active_dir,
        _stall_since=None, _stall_rest_until=None, zero_n=0, _log=_Log())
    ex.get_logger = lambda: ex._log
    ex._publish_zero_command = lambda: setattr(ex, "zero_n", ex.zero_n + 1)
    for name in ("_escape_stall_should_cut", "_stall_watchdog"):
        setattr(ex, name, types.MethodType(getattr(EscapeExecutorMixin, name), ex))
    return ex


def test_disabled_by_default_never_owns_the_tick():
    ex = _ex(cut=0.0)
    for i in range(100):
        assert ex._stall_watchdog(i * 0.05, 0.0) is False
    assert ex.zero_n == 0


def test_cuts_after_cut_sec_of_no_motion():          # 陽性対照
    ex = _ex(cut=0.8)
    owned = [ex._stall_watchdog(t, 0.0) for t in (0.0, 0.3, 0.6)]
    assert owned == [False, False, False]
    assert ex._stall_watchdog(0.85, 0.0) is True
    assert ex.zero_n == 1 and ex.escape_stall_cuts == 1


def test_rest_then_flip_direction():
    ex = _ex(cut=0.8, rest=2.0, active_dir=-1.0)
    for t in (0.0, 0.9):
        ex._stall_watchdog(t, 0.0)
    assert ex._stall_watchdog(1.5, 0.0) is True         # 休み中は 0 指令を出し続ける
    assert ex._stall_watchdog(2.8, 0.0) is True
    assert ex._stall_watchdog(2.95, 0.0) is False       # 休み明け
    assert ex._escape_direction == +1.0                 # 後退で押していたら前進へ返す
    assert ex.zero_n == 3


def test_motion_resets_the_counter():
    ex = _ex(cut=0.8)
    ex._stall_watchdog(0.0, 0.0)
    ex._stall_watchdog(0.5, 0.5)                        # 動いた
    assert ex._stall_since is None
    assert ex._stall_watchdog(1.2, 0.0) is False        # 数え直しなので 1.2 ではまだ切らない
    assert ex._stall_watchdog(2.1, 0.0) is True


def test_pure_predicate_matches_the_real_machine_case():
    ex = _ex(cut=0.8)
    assert ex._escape_stall_should_cut(0.02, 0.8) is True
    assert ex._escape_stall_should_cut(0.02, 0.5) is False
    assert ex._escape_stall_should_cut(0.30, 5.0) is False   # 動いている（這っている）なら切らない
