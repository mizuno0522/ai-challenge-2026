"""脱出の後退方向を後方の空きで決める（2026-08-29）。

【なぜ試験で幾何を固定するか】後退の舵は**直感と逆**になる。自転車モデル
θ̇ = v·tanδ/L で後退（v<0）なら左舵（δ>0）で θ が減り、θ=0 のとき車体は
(-x, -y) ＝ **右後ろ**へ下がる。＝ **後ろ左が空いているなら舵は右（負）**。
⚠️ 向きの推定は過去に外している（`-sign(κ)` が実測の 58% で逆だった）。
ここを固定しておかないと、符号を反転しても誰も気づかない。

⚠️ ホストには ROS が無いので最小スタブを置く。判定は ROS に触らないので、
   これで**実コードを叩ける**（写しではない＝符号を変えれば落ちる）。
"""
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


def _ex(rear_left, rear_right, gain=0.3):
    """判定メソッドだけを持つ最小のインスタンス（Node を作らない）。"""
    ex = types.SimpleNamespace(
        # 8方向 = 0/45/90/135/180/225/270/315 度。添字3が後ろ左・5が後ろ右。
        _free_space_m=[8.0, 8.0, 8.0, rear_left, 8.0, rear_right, 8.0, 8.0],
        ESCAPE_REV_DIR_STEER=gain,
        ESCAPE_REV_DIR_MARGIN_M=M.ESCAPE_REV_DIR_MARGIN_M,
        rev_dir_n=0, rev_dir_log="")
    ex._reverse_steer_from_map = types.MethodType(M._reverse_steer_from_map, ex)
    return ex


def test_rear_left_open_steers_right():
    """後ろ**左**が空いている → 舵は**右（負）**。"""
    s = _ex(rear_left=6.0, rear_right=1.0)._reverse_steer_from_map(0.0)
    assert s < 0.0, f"後ろ左が空いているのに舵が {s:+.3f}（右＝負を期待）"


def test_rear_right_open_steers_left():
    """後ろ**右**が空いている → 舵は**左（正）**。"""
    s = _ex(rear_left=1.0, rear_right=6.0)._reverse_steer_from_map(0.0)
    assert s > 0.0, f"後ろ右が空いているのに舵が {s:+.3f}（左＝正を期待）"


def test_symmetric_rear_keeps_the_commanded_steer():
    """左右が同じくらいなら**従来の舵をそのまま使う**（余計なことをしない）。"""
    ex = _ex(rear_left=4.0, rear_right=4.2)
    assert ex._reverse_steer_from_map(0.11) == pytest.approx(0.11)
    assert ex.rev_dir_n == 0


def test_off_by_default_never_overrides():
    """★既定 0.0 ＝ 無効。差が大きくても従来の舵を返す（挙動不変）。"""
    assert M.ESCAPE_REV_DIR_STEER == 0.0
    ex = _ex(rear_left=8.0, rear_right=0.2, gain=0.0)
    assert ex._reverse_steer_from_map(0.11) == pytest.approx(0.11)
    assert ex.rev_dir_n == 0


def test_margin_is_respected():
    """差が margin 未満なら発火しない（境界）。"""
    m = M.ESCAPE_REV_DIR_MARGIN_M
    ex = _ex(rear_left=4.0, rear_right=4.0 + m * 0.9)
    assert ex._reverse_steer_from_map(0.05) == pytest.approx(0.05)
    ex2 = _ex(rear_left=4.0, rear_right=4.0 + m * 1.1)
    assert ex2._reverse_steer_from_map(0.05) > 0.0   # 後ろ右が空 → 左（正）


def test_missing_rays_fall_back():
    """レイがまだ無い／短いときは従来の舵（起動直後で落ちないこと）。"""
    ex = _ex(rear_left=8.0, rear_right=0.2)
    ex._free_space_m = None
    assert ex._reverse_steer_from_map(0.07) == pytest.approx(0.07)
    ex._free_space_m = [1.0, 2.0]
    assert ex._reverse_steer_from_map(0.07) == pytest.approx(0.07)
