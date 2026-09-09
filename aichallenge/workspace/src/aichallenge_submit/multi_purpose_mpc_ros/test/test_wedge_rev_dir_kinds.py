"""M2: 後退の向き直しを**楔の型で絞る**（2026-09-10）。

【なぜ型で絞るか】08-18 の `1fffd79e` は後退の舵を殺して連鎖を 87→1 に減らした**正しい修正**。
しかし舵が 0 だと Δψ = s·tan(δ)/L = 0 ＝ **いくら下がっても向きが 1 度も戻らない**。
壁に斜めに刺さった型（§102.16.2・全開フルロックで 12 秒に 0.84 m）はそれでは出られない。
＝ **全型に舵を戻す**（08-18 の成果を捨てる）でも**全型で殺す**（壁型が出られない）でもなく、
**型で分ける**のが唯一の両立。ここはその切り替えが正しく効くことだけを固定する。

⚠️ 一番危ないのは「型が分からないのに絞ってしまう」こと。分類器 OFF や判定失敗のときに
   抑止すると、**静かに機構を殺す**（発火数だけ見ても気づけない）。その場合は絞らない。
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

M = EscapeExecutorMixin
COMMANDED = 0.111        # 「従来の舵」。返ってきたらゲートが効いている印


def _ex(kind, kinds, rear_left=6.0, rear_right=1.0, gain=0.3):
    ex = types.SimpleNamespace(
        _free_space_m=[8.0, 8.0, 8.0, rear_left, 8.0, rear_right, 8.0, 8.0],
        ESCAPE_REV_DIR_STEER=gain,
        ESCAPE_REV_DIR_MARGIN_M=M.ESCAPE_REV_DIR_MARGIN_M,
        WEDGE_REV_DIR_KINDS=kinds,
        _wedge_kind_now=kind,
        rev_dir_n=0, rev_dir_skip_n=0, rev_dir_log="")
    ex._reverse_steer_from_map = types.MethodType(M._reverse_steer_from_map, ex)
    return ex


def test_default_is_all_kinds():
    """既定（空文字）＝**従来どおり全型に当てる**。挙動不変の保証。"""
    assert M.WEDGE_REV_DIR_KINDS == ""
    for k in ("wall", "pinched", "intent", "unknown", None):
        s = _ex(k, "")._reverse_steer_from_map(COMMANDED)
        assert s < 0.0, f"型 {k} で既定なのに向き直しが効かなかった（{s:+.3f}）"


def test_wall_only_fires_on_wall():
    """`"wall"` を指定したら**壁型だけ**向き直しが効く。"""
    s = _ex("wall", "wall")._reverse_steer_from_map(COMMANDED)
    assert s < 0.0, f"壁型なのに効かなかった: {s:+.3f}"


def test_wall_only_leaves_other_kinds_untouched():
    """★他の型は**一字一句従来の舵**（08-18 の成果を保つ）。"""
    for k in ("pinched", "intent", "unknown"):
        ex = _ex(k, "wall")
        s = ex._reverse_steer_from_map(COMMANDED)
        assert s == COMMANDED, f"型 {k} は素通しのはずが {s:+.3f} になった"
        assert ex.rev_dir_skip_n == 1, "抑止した回数が数えられていない（陽性対照）"


def test_unknown_kind_is_not_suppressed():
    """⚠️ 型が分からない（分類器 OFF・判定失敗）ときは**絞らない**。

    ここを間違えると、分類器を切った瞬間に向き直りが黙って死ぬ。
    """
    ex = _ex(None, "wall")
    s = ex._reverse_steer_from_map(COMMANDED)
    assert s < 0.0, f"型 None で抑止されてしまった: {s:+.3f}"
    assert ex.rev_dir_skip_n == 0


def test_multiple_kinds_are_accepted():
    """カンマ区切りで複数指定できる（空白は無視）。"""
    for k in ("wall", "unknown"):
        assert _ex(k, " wall , unknown ")._reverse_steer_from_map(COMMANDED) < 0.0
    assert _ex("pinched", "wall,unknown")._reverse_steer_from_map(COMMANDED) == COMMANDED


def test_gate_off_still_wins():
    """利得 0.0（機構そのものが OFF）なら型に関わらず従来の舵。"""
    assert _ex("wall", "wall", gain=0.0)._reverse_steer_from_map(COMMANDED) == COMMANDED
