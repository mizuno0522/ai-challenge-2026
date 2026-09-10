"""G（壁押し付けカット）— 本来の検知と、★武装の門（2026-09-10 §102.31）。

【なぜ門が要るか】グリッドで発進を待つ間、車は**静止したまま加速指令 +2.0** を出し続ける。
これは G の検知条件（正のアクセル > accel かつ |v| < 0.15 が push_sec 継続）と**完全に一致**する。
31 レースの実測で発火の **97.7% がレース開始前**（中央 −15.6 s・p90 −3.7 s）で、
害も出ていた——**停止→発進が +0.50 s 遅れる**（= `wall_cut_sec` ちょうど 1 回分。
帰無ペアの差 0.1 s に対し雑音の 5 倍）。実機は 7 分の走行の入口で 0.5 秒を失う。

⚠️ 門が「本来の検知まで殺していない」ことも固定する（一度動いたあとは従来どおり働く）。
   ここが崩れると、実機で守りたかった「壁に押し付けたまま空転」を静かに取りこぼす。
"""
import sys
import types

# ホストに ROS が無いので最小スタブを置く。判定は ROS に触らない（ログ 1 行だけ）ので、
# これで**実コードを叩ける**（写しではない＝門を外せば陽性対照の試験が落ちる）。
for _n in ("rclpy", "rclpy.node", "rclpy.qos", "nav_msgs", "nav_msgs.msg",
           "geometry_msgs", "geometry_msgs.msg", "std_msgs", "std_msgs.msg",
           "autoware_auto_control_msgs", "autoware_auto_control_msgs.msg",
           "autoware_auto_vehicle_msgs", "autoware_auto_vehicle_msgs.msg",
           "autoware_auto_planning_msgs", "autoware_auto_planning_msgs.msg",
           "v2x_msgs", "v2x_msgs.msg", "rclpy.time", "rclpy.duration"):
    sys.modules.setdefault(_n, types.ModuleType(_n))
for _m, _attrs in (
        ("rclpy.node", ("Node",)),
        ("rclpy.qos", ("QoSProfile", "QoSHistoryPolicy", "QoSReliabilityPolicy",
                       "DurabilityPolicy")),
        ("nav_msgs.msg", ("Odometry", "Path")),
        ("geometry_msgs.msg", ("PoseStamped", "Pose2D")),
        ("std_msgs.msg", ("Bool", "Float32", "Float32MultiArray")),
        ("autoware_auto_control_msgs.msg", ("AckermannControlCommand",)),
        ("autoware_auto_vehicle_msgs.msg", ("GearCommand",)),
        ("autoware_auto_planning_msgs.msg", ("Trajectory",)),
        ("v2x_msgs.msg", ("V2XVehiclePositionArray",))):
    for _a in _attrs:
        setattr(sys.modules[_m], _a, type(_a, (), {}))


class _Log:
    def warn(self, *a, **k): pass
    def info(self, *a, **k): pass


def _node(arm_speed=0.5, push_sec=1.0, cut_sec=0.5, accel_th=0.3):
    """判定メソッドだけを持つ最小のインスタンス（Node を作らない）。"""
    from multi_purpose_mpc_ros.mppi_controller import MppiControllerNode
    n = types.SimpleNamespace(
        _wall_cut_push_sec=push_sec, _wall_cut_sec=cut_sec, _wall_cut_accel=accel_th,
        _wall_cut_arm_speed=arm_speed, _wall_cut_armed=(arm_speed <= 0.0),
        _push_since=None, _wall_cut_until=None, _wall_cut_count=0)
    n.get_logger = lambda: _Log()
    n._wall_cut_update = types.MethodType(MppiControllerNode._wall_cut_update, n)
    return n


def _grid_hold(n, seconds=12.0, dt=0.1, accel=2.0):
    """グリッドの待機を再現: 静止（v=0）のまま加速指令を出し続ける。"""
    cuts = 0
    t = 0.0
    while t < seconds:
        out = n._wall_cut_update(accel, 0.0, t)
        if out <= 0.0:
            cuts += 1
        t += dt
    return cuts


def test_no_firing_while_waiting_on_the_grid():
    """★門あり: 発進前の 12 秒間、一度も切らない。"""
    n = _node(arm_speed=0.5)
    assert _grid_hold(n) == 0, "グリッドで誤発火した"
    assert n._wall_cut_count == 0


def test_positive_control_without_the_gate_it_does_fire():
    """★陽性対照: 門を外す（arm_speed=0）と**同じ入力で発火する**。

    これが落ちるなら試験が欠陥を再現できていない＝門の効果を測れていない。
    """
    n = _node(arm_speed=0.0)
    assert _grid_hold(n) > 0, "門を外しても発火しない＝この試験は欠陥を再現できていない"
    assert n._wall_cut_count >= 5, f"実測は 12 秒で 5 回以上（{n._wall_cut_count} 回）"


def test_it_still_works_after_the_car_has_moved():
    """★門は本来の検知を殺さない: 一度動けば従来どおり押し付けを切る。"""
    n = _node(arm_speed=0.5)
    _grid_hold(n, seconds=5.0)                 # 待機（発火しない）
    n._wall_cut_update(2.0, 3.0, 5.0)          # 走り出した＝武装
    assert n._wall_cut_armed is True
    t, cut = 5.1, False
    while t < 12.0:                             # 壁に押し付けて空転
        if n._wall_cut_update(2.0, 0.0, t) <= 0.0:
            cut = True
        t += 0.1
    assert cut and n._wall_cut_count >= 1, "動いたあとなのに押し付けを切らない"


def test_disabled_is_untouched():
    """既定（push_sec=0.0 ＝ G 自体が OFF）は入力をそのまま返す。"""
    n = _node(push_sec=0.0)
    assert n._wall_cut_update(2.0, 0.0, 1.0) == 2.0


def test_cut_lasts_exactly_cut_sec():
    """切る長さは `wall_cut_sec`。⚠️ここが伸びると「理由なき停止」の反則に近づく。"""
    n = _node(arm_speed=0.0, push_sec=1.0, cut_sec=0.5)
    t = 0.0
    while n._wall_cut_count == 0:               # 最初の発火まで進める
        n._wall_cut_update(2.0, 0.0, t); t += 0.1
        assert t < 5.0, "発火しない"
    fired = t
    assert n._wall_cut_update(2.0, 0.0, fired + 0.3) <= 0.0, "0.3s 後はまだ切っているはず"
    # 0.5s を過ぎたら、押し付けが再度 push_sec 続くまでは切らない
    assert n._wall_cut_update(2.0, 0.0, fired + 0.6) == 2.0, "cut_sec を過ぎても切り続けている"


def test_moving_car_at_full_throttle_is_never_cut():
    """速度が乗っていれば（|v|>=0.15）全開でも切らない＝清走に無風。"""
    n = _node(arm_speed=0.0)
    t = 0.0
    while t < 10.0:
        assert n._wall_cut_update(2.0, 5.0, t) == 2.0
        t += 0.1
    assert n._wall_cut_count == 0
