"""前進相の空振り打ち切り（2026-08-25）。**クラウドの実測値で発火することを固定する。**

なぜ単体試験で固定するのか
--------------------------
脱出はローカルの通常走行では 1本に 1-3回しか起きず、楔ハーネスでも出ない回がある。
＝ 走行での陽性対照が取れないことがある。一方で**トリガ条件はクラウドの実データで
観測済み**なので、その実測値をそのまま入力にして「この場面で発火する／しない」を
コードに対して固定しておく。走行の陽性対照の代わりにはならないが、
「一度も実行されたことのない枝を出荷する」状態は避けられる。
"""
import sys
import types

# ⚠️ ホストには ROS が無いので、import 時に要るだけの最小スタブを置く。
# 判定式は ROS に一切触らないので、これで**実コードを叩ける**（写しではない）。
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


def _ex(sec=0.8, m=0.10):
    """判定式だけを持つ最小のインスタンス（Node を作らない）。"""
    ex = types.SimpleNamespace(
        ESCAPE_FWD_STALL_SEC=sec, ESCAPE_FWD_STALL_M=m,
        _fwd_stall_should_abort=None)
    ex._fwd_stall_should_abort = types.MethodType(
        EscapeExecutorMixin._fwd_stall_should_abort, ex)
    return ex


def test_fires_on_the_measured_cloud_cases():
    """run53 / run60 / run56 で実際に起きた空振りを拾えること。"""
    ex = _ex()
    # ⚠️ 引数は**符号つきの前進量**。run60 の「2.5秒で正味0.24m」は
    #    「後ろへ転がってから少し前」なので、0.8秒時点の前進量は**負**である。
    assert ex._fwd_stall_should_abort(+1.0, 2.5, 0.05) is True    # run53（14秒の起点）
    assert ex._fwd_stall_should_abort(+1.0, 0.8, -0.31) is True   # run60 型（まだ後ろへ転がっている）
    assert ex._fwd_stall_should_abort(+1.0, 0.8, 0.08) is True    # 前へ出ていない


def test_does_not_fire_on_a_forward_phase_that_is_moving():
    """前へ出ている相は切らない（切ると抜け出す動きを潰す）。"""
    ex = _ex()
    assert ex._fwd_stall_should_abort(+1.0, 2.5, 1.00) is False
    assert ex._fwd_stall_should_abort(+1.0, 0.5, 0.02) is False   # まだ 0.8秒に達していない


def test_never_fires_on_the_reverse_phase():
    """後退には掛けない。**動ける方向は毎回 後退**だった（run60: 2.95/2.86/2.53/1.03m）。"""
    ex = _ex()
    assert ex._fwd_stall_should_abort(-1.0, 3.5, 0.02) is False
    assert ex._fwd_stall_should_abort(-1.0, 2.5, -2.95) is False   # 後退は前進量が負でも切らない


def test_is_off_by_default():
    """既定 0.0 では何があっても発火しない（＝挙動不変）。"""
    ex = _ex(sec=0.0)
    assert ex._fwd_stall_should_abort(+1.0, 2.5, 0.05) is False
