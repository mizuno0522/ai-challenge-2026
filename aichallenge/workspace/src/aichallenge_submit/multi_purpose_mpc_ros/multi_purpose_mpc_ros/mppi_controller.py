"""MPPI を ROS ノードとして動かす。

役割は「他車が絡む場面だけを担当する追従制御器」。清走は従来どおり NMPC が担い、
control_selector が 0.25秒のクロスフェードで切り替える。

NMPC との決定的な違い
---------------------
NMPC は参照経路を横にずらしてもらわないと避けられず、その指令は QP の都合で
ほとんど実行されない（実測のオフセット実現率 +0.23）。MPPI は他車を**コスト**として
直接持つので、参照経路は素の（ずらしていない）レースラインのままでよい。
避けるかどうか・どちらへ避けるかは、壁コストと他車コストの綱引きが決める。

engage（MPPI へ渡す）条件
-------------------------
「前方に追い越し得る車がいるときだけ入り、一度入ったらラッチし、ラインへ復帰・
単独・走れていることを確認してから返す」。全方位の距離だけで判定すると、10〜15m を
うろつく相手でトリガが点滅して切替が毎秒往復する（1位チームが実測27〜29回/走行と
記録している）。
"""

import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped as _PitPoseStamped
from rclpy.qos import QoSProfile as _PitQoS, DurabilityPolicy as _PitDur
from std_msgs.msg import Bool, Float32, Float32MultiArray
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_vehicle_msgs.msg import GearCommand
from autoware_auto_planning_msgs.msg import Trajectory
from v2x_msgs.msg import V2XVehiclePositionArray

from multi_purpose_mpc_ros.core.escape_executor import EscapeExecutorMixin
from multi_purpose_mpc_ros.core import v2x_latency
from multi_purpose_mpc_ros.core.mppi import (
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MppiControllerNode(EscapeExecutorMixin, Node):
    def __init__(self):
        super().__init__("mppi_controller")

        self._rate = self.declare_parameter("control_rate", 30.0).value
        self._idle_rate = self.declare_parameter("idle_control_rate", 15.0).value
        # engage 条件
        self._emergency_dist = self.declare_parameter("emergency_dist", 5.0).value
        self._trigger_dist = self.declare_parameter("trigger_dist", 14.0).value
        self._lane_halfwidth = self.declare_parameter("lane_halfwidth", 1.6).value
        self._release_clear_dist = self.declare_parameter("release_clear_dist", 12.0).value
        self._release_cte = self.declare_parameter("release_cte", 0.5).value
        self._release_head = self.declare_parameter("release_head", 0.25).value
        self._release_speed = self.declare_parameter("release_speed", 3.0).value
        self._release_hold = self.declare_parameter("release_hold", 1.0).value
        self._min_engage_speed = self.declare_parameter("min_engage_speed", 3.0).value
        self._max_head_err = self.declare_parameter("max_head_err", 0.6).value
        # 【engage の絞り込み・2026-08-01】詳細は _update_engage のコメント。
        # 横シフトがこの量に達していれば「コミットした」とみなす[m]
        self._engage_min_offset = self.declare_parameter("engage_min_offset", 0.5).value
        # 1回の engage で MPPI に握らせる上限[s]。寄り切りは数秒で終わるので、
        # これを超えているのは追い越しが成立していない＝返したほうがよい状態。
        self._max_engage_sec = self.declare_parameter("max_engage_sec", 6.0).value
        self._engage_cooldown = self.declare_parameter("engage_cooldown", 3.0).value
        # 【至近距離での無条件 engage を切れるようにする・2026-08-01】
        # 「NMPC は横回避を持たないから至近距離では MPPI へ」という理屈で入れたが、
        # その場面は bt_navigator の EmergencyStop / IsCollisionImminent が既に
        # 担当している。二重に持つと、**最も危険な瞬間にライン保持の弱いほうへ
        # 運転を渡す**ことになる。false で切って比較できるようにする。
        # 【既定を環境変数で上書きできるようにする・2026-08-13】
        # launch の arguments に -p を足す方式は届かなかった（compose の env には
        # 入っているのに ros2 param get が True のまま）。USE_MPPI が
        # reference.launch.xml で $(env ...) を使っているのと同じく、ノード自身が
        # 環境変数を読むのが確実。⚠️ compose は env を**明示列挙**して渡すので
        # docker-compose.yml への登録も必要（登録漏れで走行を1本無駄にした）。
        import os as _os
        # 【CONTROL_STACK=mppi なら MPPI が唯一の追従器・2026-08-21】
        # そのときは engage の条件も打ち切りも意味を持たない（渡す相手が居ない）。
        # フラグを増やさず、スタックの選択から自明に決める。
        # 戦術の判断元。true で bt_navigator（既定）、false で自前の RaceTactics。
        # 【既定を false へ戻す・2026-08-22 実走で判明】
        # `/bt_navigator/applied_offset` は **Pure Pursuit 用の信号**で、MPC は使っていない。
        # bt_navigator のコメント（publish_applied_offset）:
        #   「追い越し中だけ Pure Pursuit へ渡す。横オフセットの実現率は MPC +0.23 に対し
        #     PP +0.95。オフセットを出している = PP の出番、が定義そのもの」
        # ＝ MPC が追うのは**クランプ済みの最終軌道**であって、この生値ではない。
        # ⚠️ これを MPPI の横目標にすると、走路外の値をそのまま追う。実走で
        #    **97%の時間 -2.30m に張り付き**（コリドーの片側許容は中央1.17m）、
        #    壁に押し付けられて **両車とも停止**した。
        # ⚠️ 同じコメントに「s=304 で参照線の左+5.75m（許容4.57m）まで飛び出して壁に刺さった」
        #    という PP での実績まで書かれている。**読まずに流用したのが誤り。**
        # ⚠️ 今夜7件目の「同じトピックの違う読み方」。速度上限と**同じ間違いを同じ
        #    リファクタの中で2箇所**やっていた。
        _bt = _os.environ.get("MPPI_USE_BT_TACTICS", "false").strip().lower()
        self._use_bt_tactics = self.declare_parameter(
            "use_bt_tactics", _bt not in ("false", "0", "no")).value
        # ⚠️【既定を mppi へ・2026-08-22 クラウドで車が1mmも動かず判明】
        # launch 側は `$(env CONTROL_STACK mppi)` で既定 mppi にしてあるので、
        # **env が無い環境（クラウド）でも MPPI ノードは起動する**。ところがここの
        # 既定が "mpc" のままだと `_sole_controller=False` になり、指令の出力先が
        # `/control/command/control_cmd_mppi` になる。CONTROL_STACK=mppi の構成では
        # control_selector を起動しないので **誰も購読しておらず、車は1mmも動かない**。
        # ローカルの eval は docker-compose が CONTROL_STACK=mppi を明示するので通り、
        # **クラウドだけ落ちる**（＝ローカルの検証をすり抜ける）。
        # ⚠️ launch とノードの既定は**必ず同じ値**にすること。片方だけ変えない。
        self._sole_controller = (
            _os.environ.get("CONTROL_STACK", "mppi").strip().lower() == "mppi")
        self._always_engage = self._sole_controller
        _emg = _os.environ.get("MPPI_EMERGENCY", "true").strip().lower()
        self._use_emergency_engage = self.declare_parameter(
            "use_emergency_engage", _emg not in ("false", "0", "no")).value
        self._engaged_since = None
        # 【ロールアウトの検算・2026-08-21】0 で無効。predict の地平[s]。
        self._pred_horizon = self.declare_parameter("pred_diag_horizon_s", 1.0).value
        self._pred_q = deque()
        self._pred_err_eng, self._pred_err_off = [], []
        self._last_state, self._last_t = None, 0.0
        self._pred_last_report = 0
        self._wall_diag = []
        self._engage_cooldown_until = None
        self._gain = self.declare_parameter("steering_tire_angle_gain_var", 1.639).value

        cfg = MPPIConfig(
            num_samples=int(self.declare_parameter("num_samples", 256).value),
            horizon=int(self.declare_parameter("horizon", 33).value),
            rollout_dt=self.declare_parameter("rollout_dt", 0.08).value,
            temperature=self.declare_parameter("temperature", 55.0).value,
            ay_max=self.declare_parameter("ay_max", 11.5).value,
            # 壁バリアが立ち上がる境界までの距離。既定 0.85 ＝ 現行のまま。
            # 幾何的には 半幅0.650 + ヨー張り出しp90 0.349 = 0.999 が要る（実測の接触点 0.98m）。
            track_bound_clearance=self.declare_parameter(
                "track_bound_clearance", 0.85).value,
            a_max=self.declare_parameter("a_max", 2.0).value,   # 【T15・2026-08-30】eval で −0.47 秒/周・壁不変
            # 【★縦の指令上限・2026-08-29】v_max は `v_target_ref` の上限＝
            # **指令速度の天井**（サンプル上限は v_cmd_max=12.5 で分離済み）。
            # 2位チームの control_cmd は cmd_v 上限 **10.00**・cmd_acc max **2.05**
            # に対し、我々は cmd_v 9.73-9.83（=v_max 9.72）・cmd_acc **+1.50 固定**。
            # 直線 s30-90 の清走 v は 相手 9.8-9.9 対 我々 8.3-9.1。
            # ⚠️ 既定は変えない（35 km/h・1.5）。env で上げて測るための配線。
            v_max=self.declare_parameter("v_max", 10.0).value,   # 【T15・2026-08-30】2 位チームの指令値
            # コスト重みは走行中に振れるようにする。MPPI の調整はここが主戦場で、
            # 再ビルドを挟むと1本8分かかるため ros2 param で回せることが効く。
            w_cte=self.declare_parameter("w_cte", 150.0).value,
            w_head=self.declare_parameter("w_head", 20.0).value,
            w_speed=self.declare_parameter("w_speed", 6.0).value,
            w_prog=self.declare_parameter("w_prog", 1.0).value,
            # 【800 -> 30000・2026-08-11 実測】800 では止まった車を **すり抜けるほうが安い**。
            # 線を離れる代償に対して他車ペナルティが桁で足りていなかった。
            # 閉ループの通過試験（この w_cte=150 の下で）: 800 不通過 / 30000 は 2.3〜2.4秒で通過
            # （横 1.62m）/ 60000 は避けすぎて 9.6秒・2.7m/s。詳細は core/mppi.py の w_obs。
            w_obs=self.declare_parameter("w_obs", 30000.0).value,
            # 【他車楕円の横半径・2026-08-25 1.8 → 1.45】同じ「横の隙間」を測る値が
            # 3箇所で食い違っていた:
            #     r_safe_lat 1.8（ここ・コスト） / pass_clearance 1.7（着手ゲート）
            #     lane_min_clearance 1.30（物理＝両車の半幅の和）
            #   作れる分離は約1.0m（[[pass_needs_more_separation_than_we_can_make]]）で
            #   **物理的に通れる 1.30 を越えても 1.8 まで罰する**ため、
            #   「通るより止まるほうがコストが安い」構造になっていた。
            # 1.45 = lane_min_clearance 1.30 + 0.15（横の追従誤差 p90 0.121m を覆う）。
            # ⚠️ 追突側に効きうる。合格は機構量（幅不足秒→0 / **通過時の実測横分離 >=1.30 が100%**）で、
            #    グリッドで crash が出たら即戻す。「出なかったから安全」とは読まない。
            # ⚠️ `pass_clearance` と**同時でないと効かない**（片方だけ下げても、もう片方が止める）。
            # ⚠️【2026-08-25 A/B 不採用】1.45 へ揃える案を ABBA 3ペア6本で測り、
            #    **主指標が逆に動いた**（通れたのに拒否した秒 4.23 → 7.63）。
            #    crash も 6.7 → 19.8（1本 38.7 は観測した雑音床 0-30.2 を超過）、総秒 +83.7。
            #    ＝「1.30 で通れるのに 1.8 で止めている」という**診断は生きている**が、
            #      「閾値を1本に揃える」という**処方は否決**。出荷値へ戻す。
            r_safe_lat=self.declare_parameter("r_safe_lat", 1.8).value,
            # 【真横だけ緩める・2026-08-25】0.0 で無効（＝従来と完全に同一）。
            # 一律に下げる案は同日に A/B 不採用（crash が全部「後方斜め」型）。
            # ここは**縦位置の関数**なので、真横だけ緩めて後方斜めは守る。
            r_safe_lat_beside=self.declare_parameter("r_safe_lat_beside", 0.0).value,
            beside_lon_m=self.declare_parameter("beside_lon_m", 1.0).value,
            # 【★舵の平滑・2026-08-29】1位チームとの最大の差は**舵**だった:
            # 舵速度 p95 我々 2.7-2.8 rad/s 対 彼ら 0.7、舵の反転 15-17回/周 対 0.2-0.8。
            # 減速の急さと直線の壁距離は同等なので、差は「ふらつき」に絞られる。
            # ⚠️ 既定は不変。env で動かして測るための配線。
            sigma_steer=self.declare_parameter("sigma_steer", 0.055).value,
            # 【★舵上限を可動範囲まで開ける・2026-09-07 §82】core 既定 32° は AWSIM 旧 maxSteerAngle
            # 由来で、車両定義（vehicle_info max_steer_angle 0.64rad=36.7°）より狭い。利用者指示
            # 「test4 はハンドルの切り角の制限を可動範囲まで広げて探索する」。既定 32.0＝挙動不変、
            # ゲートでは MPPI_DELTA_MAX_DEG=36.7。脱出の後退舵クリップ（_escape_delta_max）も連動。
            delta_max=float(np.deg2rad(float(self.declare_parameter("delta_max_deg", 32.0).value))),
            # 【★近接時の広探索・2026-09-07 §75】core/mppi.py に実装済みだが配線ゼロだった。
            # 低速×前方近接のときだけ舵のサンプリング幅を広げる（サロゲート実測: 低速の脱出経路が
            # 既定 sigma で 0/256・0.40 で 56/256）。既定 0.0 ＝ 従来と同一。
            close_sigma_steer=self.declare_parameter("close_sigma_steer", 0.0).value,
            close_rollout_dt=self.declare_parameter("close_rollout_dt", 0.0).value,
            close_speed_mps=self.declare_parameter("close_speed_mps", 1.5).value,
            close_gap_m=self.declare_parameter("close_gap_m", 6.0).value,
            steer_knots=int(self.declare_parameter("steer_knots", 8).value),
            smooth_window=int(self.declare_parameter("smooth_window", 9).value),
            lp_cutoff_hz=self.declare_parameter("lp_cutoff_hz", 0.0).value,
            # 【アクチュエータの較正・2026-08-20】実現タイヤ角 = 0.515*ワイヤ(t-0.25s)。
            # ワイヤへは gain(1.639) を掛けるので、内部δに対する実現率は 0.515*1.639。
            # core の既定は 1.0/0.0（＝無効）だが、実車ではこれを入れないと
            # ロールアウトが 1秒先で 1.57m ずれ、壁の余裕を評価できない。
            steer_realize_gain=self.declare_parameter(
                "steer_realize_gain", 0.515 * 1.639).value,
            steer_tau=self.declare_parameter("steer_tau", 0.25).value,
            # 実現タイヤ角の変化率上限。0 で無効（既定）。AWSIM の maxSteerRate は
            # 1.40rad/s だが、まず**保守側**の 1.0 から測る。実測で MPPI は p90 2.33rad/s。
            steer_rate_max=self.declare_parameter("steer_rate_max", 0.0).value,
            # 速度サンプルの上限。目標(v_max)と分けないと平均が目標を下回る（core の注記参照）。
            # 【★M1 SDF 壁コスト・2026-08-29】0.0 で無効（挙動不変）。
            w_sdf=self.declare_parameter("w_sdf", 400.0).value,
            sdf_margin=self.declare_parameter("sdf_margin", 1.3).value,
            obs_capsule=bool(self.declare_parameter("obs_capsule", True).value),
            obs_cap_len=self.declare_parameter("obs_cap_len", 2.36).value,
            obs_cap_wid=self.declare_parameter("obs_cap_wid", 1.12).value,
            obs_lat_margin=self.declare_parameter("obs_lat_margin", 0.35).value,
            obs_clearance=self.declare_parameter("obs_clearance", 0.35).value,
            obs_ignore_behind_m=self.declare_parameter("obs_ignore_behind_m", 3.0).value,
            hard_stop_cap_mps=float(self.declare_parameter("hard_stop_cap_mps", 0.0).value),
            hard_cap_excess_mps=float(self.declare_parameter("hard_cap_excess_mps", 0.0).value),
            v_cmd_max=self.declare_parameter("v_cmd_max", 12.5).value,
            # 【予測にだけ使う加速上限・2026-08-22 有効化】core に用意されていたが既定0＝無効
            # だった。モデルの a_max=1.5 は AWSIM 実測 0.36-0.58m/s² の約3倍で、
            # 「減速してもすぐ取り返せる」世界で計画するのでコーナーで落としすぎる。
            # harness（プラントを実測0.5に制限）で 平均8.33→8.72m/s・80秒で667→697m、
            # cte p95 は 0.61m のまま。⚠️ 出力のクリップには a_max を使い続ける。
            rollout_a_max=self.declare_parameter("rollout_a_max", 0.50).value,
            # 【★D4b: ロールアウトを弧長で刻む・2026-09-10】0.0 で無効（挙動不変）。
            # 低速で先読みが車体長より短くなる縮退（D4）への処置。高速域は従来と同一。
            arc_step_m=self.declare_parameter("arc_step_m", 0.0).value,
            arc_v_floor=self.declare_parameter("arc_v_floor", 0.5).value,
            arc_dt_max=self.declare_parameter("arc_dt_max", 0.30).value,
            # 【★A: 他車予測を参照線座標で行う・2026-09-09】0 で従来と 1bit 同じ。
            # ovx/ovy は map 座標の位置差分なので「縦/横」ではない。従来は world-y を
            # tau で潰しており、コースが world-x を横切る区間で相手の前進が消えていた。
            obs_pred_body=bool(int(self.declare_parameter("obs_pred_body", 1).value)),
            # 【★B: 周長を閉じる線分で出す・2026-09-09】0 で従来（+0.939 m 過大）。
            seam_fix=bool(int(self.declare_parameter("seam_fix", 1).value)),
        )
        self._cfg = cfg
        self._mppi = None            # 軌道を受け取ってから作る
        self._ref_built_from = None
        # 戦術層（ACC + 追い越し）。bt_navigator から移してきたもので、横シフトは
        # 経路をずらすのではなく MPPI のコストのバイアスとして渡す。
        # ⚠️【既定値は TacticsConfig と必ず揃えること・2026-08-13】
        #    ここの declare_parameter の既定が dataclass の既定を**上書きする**。
        #    実際 trigger_dist を core 側だけ 14->20 にしても、ここが 14 のままで
        #    一切効かなかった（core/mppi.py の w_cte/w_obs で既に同じ罠を踏んでいる）。
        #    lookahead / stalk_dist は元々ここに無く dataclass 既定が使われていたので、
        #    3つ揃えて振れるように明示した。
        #    大小関係 lookahead > stalk_dist > trigger_dist を壊さないこと（下でチェック）。
        _tcfg = TacticsConfig(
            side_swap_respects_rival=self.declare_parameter(
                "side_swap_respects_rival", False).value,
            overlap_hold_m=self.declare_parameter("overlap_hold_m", 0.0).value,
            overlap_probe=self.declare_parameter("overlap_probe", False).value,
            overlap_active_m=self.declare_parameter("overlap_active_m", 3.0).value,
            abeam_ego_side=bool(self.declare_parameter("abeam_ego_side", False).value),
            abeam_guard_lat=float(self.declare_parameter("abeam_guard_lat", 0.0).value),
            abeam_close_rate=float(self.declare_parameter("abeam_close_rate", 0.5).value),
            abeam_yield_floor=float(self.declare_parameter("abeam_yield_floor", 1.2).value),
            abeam_window_sec=float(self.declare_parameter("abeam_window_sec", 0.0).value),
            # ★発進の車線保持（§49）。0.0 ＝ OFF＝従来と一字一句同じ。
            # 60-80 で「発進からその距離まで自分のグリッド車線を保ち、線形に合流」。
            start_hold_m=float(self.declare_parameter("start_hold_m", 0.0).value),
            start_hold_max_m=float(self.declare_parameter("start_hold_max_m", 4.0).value),
            # ★BLOCK 退避（§55・§57）。zone 0/0 ＝ OFF。ゾーンは運営続報で差し替え。
            block_zone_s0=float(self.declare_parameter("block_zone_s0", 0.0).value),
            block_zone_s1=float(self.declare_parameter("block_zone_s1", 0.0).value),
            block_slow_mps=float(self.declare_parameter("block_slow_mps", 1.6).value),
            block_evac_lat=float(self.declare_parameter("block_evac_lat", 3.0).value),
            block_attacker_mps=float(self.declare_parameter("block_attacker_mps", 0.0).value),
            lane_pick_m=self.declare_parameter("lane_pick_m", 10.0).value,
            stalled_lead_floor_skip=self.declare_parameter(
                "stalled_lead_floor_skip", 1.2).value,
            pass_min_gap_m=self.declare_parameter("pass_min_gap_m", 0.0).value,
            lane_room_aware=self.declare_parameter("lane_room_aware", True).value,
            # ★T9: SDF を知る幅ゲート。0.0 で無効。>0 なら壁距離がこの値以上の offset までを幅とする
            sdf_room_m=float(self.declare_parameter("sdf_room_m", 1.0).value),
            # ★停止車列（安全ゲート 1）。0.0 で無効
            stopped_row_m=float(self.declare_parameter("stopped_row_m", 0.0).value),
            stopped_room_span_m=float(self.declare_parameter("stopped_room_span_m", 0.0).value),
            gate_flip_by_slack=bool(int(self.declare_parameter("gate_flip_by_slack", 0).value)),
            slow_rival_mps=float(self.declare_parameter("slow_rival_mps", 0.0).value),
            stop_brake_row_only=bool(int(self.declare_parameter("stop_brake_row_only", 0).value)),
            stopped_pass_clearance=float(self.declare_parameter("stopped_pass_clearance", 0.0).value),
            # ★§119.3 遅い相手だけ門を狭める（0.0 で無効）
            slow_gate_rival_mps=float(self.declare_parameter("slow_gate_rival_mps", 0.0).value),
            slow_pass_gate_need=float(self.declare_parameter("slow_pass_gate_need", 0.0).value),
            slow_pass_clearance=float(self.declare_parameter("slow_pass_clearance", 0.0).value),
            stopped_max_offset=float(self.declare_parameter("stopped_max_offset", 0.0).value),
            stopped_sdf_room_m=float(self.declare_parameter("stopped_sdf_room_m", -1.0).value),
            stopped_overlap_active_m=float(self.declare_parameter("stopped_overlap_active_m", 0.0).value),
            stop_brake_dec=float(self.declare_parameter("stop_brake_dec", 0.0).value),
            closing_brake_dec=float(self.declare_parameter("closing_brake_dec", 0.0).value),
            closing_brake_gap_m=float(self.declare_parameter("closing_brake_gap_m", 6.0).value),
            closing_brake_min_mps=float(self.declare_parameter("closing_brake_min_mps", 1.5).value),
            # 影計測用の比較 clearance。0.0 で無効。指令には一切使わない。
            clearance_shadow_m=self.declare_parameter("clearance_shadow_m", 0.0).value,
            pass_clear_shadow_m=self.declare_parameter("pass_clear_shadow_m", 0.0).value,
            pass_ttc_shadow_sec=self.declare_parameter("pass_ttc_shadow_sec", 0.0).value,
            pass_ttc_sec=self.declare_parameter("pass_ttc_sec", 0.0).value,
            pass_len_shadow=self.declare_parameter("pass_len_shadow", False).value,
            gate_shadow_need=self.declare_parameter("gate_shadow_need", 0.0).value,
            pass_gate_need=self.declare_parameter("pass_gate_need", 1.9).value,
            gate_latch_sec=self.declare_parameter("gate_latch_sec", 0.0).value,
            # 【2026-08-26 配線】`pass_len_min_m` は dataclass にしか無く、**env も param も
            # 無かった**（[[dead_knobs_are_a_pattern]] の①到達しない型）。A/B を事前登録した
            # 時点で気づいた。L は clamp(pass_rel_disp_m·v/rel, min, max) の下限。
            pass_len_min_m=self.declare_parameter("pass_len_min_m", 8.0).value,
            # 【★先読みの上限・2026-08-29】速いと畳む時間が足りない
            # （15m は 8.9 m/s で 1.7秒）。0' の単独失点 5件中3件が
            # 「オフセットを保持したまま狭い所へ」だった。
            pass_len_max_m=self.declare_parameter("pass_len_max_m", 15.0).value,
            # ★W1（§108）: 追い越し所要距離を「抜く間に出せる速度」で計算（0.0=従来どおり）
            pass_v_plan_mps=float(self.declare_parameter("pass_v_plan_mps", 0.0).value),
            pass_gate_hold=self.declare_parameter("pass_gate_hold", True).value,
            gate_hold_cooldown_sec=self.declare_parameter(
                "gate_hold_cooldown_sec", 15.0).value,
            gate_hold_rel_mps=self.declare_parameter("gate_hold_rel_mps", 1.0).value,
            gate_hold_rel_sec=self.declare_parameter("gate_hold_rel_sec", 1.0).value,
            gate_hold_rel_hyst=self.declare_parameter("gate_hold_rel_hyst", 0.3).value,
            gate_hold_rel_use_limit=self.declare_parameter(
                "gate_hold_rel_use_limit", False).value,
            gate_hold_rival_min=self.declare_parameter("gate_hold_rival_min", 4.0).value,
            gate_hold_near_m=self.declare_parameter("gate_hold_near_m", 0.0).value,
            commit_ban_s=self.declare_parameter("commit_ban_s", "").value,
            commit_ban_rival_min=self.declare_parameter(
                "commit_ban_rival_min", 4.0).value,
            hold_ban_s=self.declare_parameter("hold_ban_s", "").value,
            # 【★冷却を距離で解除・利用者の指摘】15秒は周の 26-30%。
            hold_release_m=self.declare_parameter("hold_release_m", 0.0).value,
            hold_block_slow_exempt=self.declare_parameter(
                "hold_block_slow_exempt", 0.0).value,
            wall_abort_m=self.declare_parameter("wall_abort_m", 0.0).value,
            wall_abort_yaw_m=self.declare_parameter(
                "wall_abort_yaw_m", 0.35).value,
            pass_clearance_wide=self.declare_parameter("pass_clearance_wide", 0.0).value,
            commit_rel_min_mps=self.declare_parameter("commit_rel_min_mps", 2.0).value,
            commit_rival_min_mps=self.declare_parameter(
                "commit_rival_min_mps", 5.5).value,
            commit_rel_sec=self.declare_parameter("commit_rel_sec", 1.0).value,
            commit_rel_hyst=self.declare_parameter("commit_rel_hyst", 0.3).value,
            pass_gate_hold_shadow=self.declare_parameter(
                "pass_gate_hold_shadow", True).value,
            pass_gate_hold_hyst=self.declare_parameter("pass_gate_hold_hyst", 0.3).value,
            gate_loose_shadow=self.declare_parameter("gate_loose_shadow", False).value,
            stopped_min_gap_m=self.declare_parameter("stopped_min_gap_m", 0.0).value,
            # 【相手を走路境界にする・2026-08-25】0.0 で無効（既定・挙動不変）。A/B は MPPI_RIVAL_BOUND。
            overtake_acc_clear_m=self.declare_parameter("overtake_acc_clear_m", 0.0).value,   # 【2026-08-31】寄り切るまで ACC を残す
            rival_bound_m=self.declare_parameter("rival_bound_m", 0.0).value,
            trigger_dist=self.declare_parameter("trigger_dist_ot", 14.0).value,
            lookahead=self.declare_parameter("lookahead_ot", 20.0).value,
            stalk_dist=self.declare_parameter("stalk_dist", 18.0).value,
            pass_clearance=self.declare_parameter("pass_clearance", 1.7).value,
            max_offset=self.declare_parameter("max_offset", 2.5).value,
            stalk_offset=self.declare_parameter("stalk_offset", 0.8).value,
            kappa_max=self.declare_parameter("kappa_max", 0.20).value,
            kappa_hard_max=self.declare_parameter("kappa_hard_max", 0.28).value,
            # ⚠️ MPPIConfig.seam_fix と**同じ値**を使う（上で declare 済みなので get で読む）。
            seam_fix=bool(int(self.get_parameter("seam_fix").value)),
        )
        if not (_tcfg.lookahead > _tcfg.stalk_dist > _tcfg.trigger_dist):
            self.get_logger().warn(
                f"[戦術] 距離の大小関係が壊れている: lookahead={_tcfg.lookahead:.1f} > "
                f"stalk={_tcfg.stalk_dist:.1f} > trigger={_tcfg.trigger_dist:.1f} "
                "を満たしていない。lead を見つける前に仕掛ける/寄せる前に仕掛ける、"
                "といった不整合が起きる")
        self._tactics = RaceTactics(_tcfg)
        self._tcfg = _tcfg   # シーン切替の初期化で作り直すために保持（§83）
        self._tac_diag = ""
        self._last_tick_t = None

        # 走路幅の実測に使う占有格子。読めなければ定数へフォールバックする
        # （地図が無いだけで制御が止まるほうが害が大きい）。
        self._max_width = self.declare_parameter("max_width", 6.0).value
        map_yaml = self.declare_parameter(
            "map_yaml_path", "env/final_ver3/occupancy_grid_map.yaml").value
        self._map = None
        try:
            from ament_index_python.packages import get_package_share_directory
            from multi_purpose_mpc_ros.core.map import Map
            import os
            p = os.path.join(
                get_package_share_directory("multi_purpose_mpc_ros"), map_yaml)
            self._map = Map(p)
            self.get_logger().info(f"占有格子を読み込み: {p}")
        except Exception as e:                                  # noqa: BLE001
            self.get_logger().warn(
                f"占有格子を読めなかったので走路幅は定数で代用する: {e}")

        self._ego_vehicle_id = self.declare_parameter("ego_vehicle_id", "").value
        self._odom = None
        self._rivals = []
        self._v2x_prev = {}     # vehicle_id -> (x, y, t)
        self._v2x_vel = {}      # vehicle_id -> (vx, vy)
        self._engaged = False
        self._release_since = None
        self._solve_ms = []
        # 【達成制御周期・2026-08-22】solve 時間ではなく**tick の実間隔**。
        # 妥当性ゲートを MPC 側と同じ形式で掛けるために出す。
        self._tick_dt = []
        # 稼働率（MPPI が実際に運転している時間の割合）。絞り込みの効きを直接見る。
        self._engaged_ticks = 0
        self._total_ticks = 0
        self._duty_commit = 0      # 横に出すコミット中
        self._duty_emergency = 0   # 至近距離での無条件 engage
        self._duty_tail = 0        # 解除待ちの余韻

        self.create_subscription(
            Odometry, "/localization/kinematic_state", self._on_odom, 1)
        # simple_trajectory_generator は BEST_EFFORT/KEEP_LAST(1) で出す。rclpy の既定は
        # RELIABLE なので、合わせないと購読が QoS 不一致で1通も届かない。
        traj_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # 【素の軌道を購読する・2026-08-01】
        # `trajectory` は bt_navigator の出力で、**すでに横オフセットが乗っている**。
        # それを参照線だと思って MPPI がさらに lateral_offset を足すと、狙いが
        # 二重に積まれる（実測で bt_navigator -1.8m + MPPI -2.5m = -4.3m になりうる）。
        # 走路幅も「ずれた線からの幅」になり基準が狂う。bt_navigator を通す前の
        # raw_trajectory を見れば、戦術層は MPPI 側の一箇所だけになる。
        traj_topic = self.declare_parameter(
            "trajectory_topic", "/planning/scenario_planning/raw_trajectory").value
        self.create_subscription(Trajectory, traj_topic, self._on_traj, traj_qos)
        # 【戦術の判断は bt_navigator に一本化する・2026-08-22】
        # これまで MPPI は自前の RaceTactics で「追い越すか・どれだけ横へ出すか・
        # 速度をどこまで落とすか」を**独自に**決めていた。bt_navigator も同じことを
        # 決めているので、**同じ判断を2箇所が持つ**状態だった（このリポジトリが
        # ギア発行・コリドー余裕・車幅で繰り返し踏んだ形）。しかも MPPI 側の戦術は
        # 禁止帯・コリドー・s座標といった**地図の知識を持っていない**。
        # ⚠️ さらに一騎打ちの前提として重要: MPC は bt_navigator の最終軌道
        #    （オフセット焼き込み済み）を追い、MPPI は素の軌道＋自前判断を追っていた。
        #    ＝**別々の計画を比べていた**。ここを揃えないと制御器の比較にならない。
        # ⚠️ 二重適用に注意: bt_navigator の最終軌道は**既に横にずれている**ので、
        #    そちらを追いながら applied_offset をコストに足すと 2倍ずれる。
        #    MPPI の設計思想（経路は素のまま・目標位置をコストで動かす）を活かし、
        #    **幾何は素の軌道のまま／横目標と速度上限だけ bt_navigator から取る**。
        self._bt_offset = 0.0
        self._bt_overtake = False
        self._bt_speed_cap = float("inf")
        # ⚠️【購読はフラグが立っているときだけ作る・2026-08-22 実走で修正】
        # 以前は購読を**無条件に**作り、フラグは「値を使うか」だけを切り替えていた。
        # そのため BT戦術を既定OFFに戻しても購読は残り、実走で
        #     RuntimeError: Unable to convert call argument to Python object
        #     （rclpy の take_message ＝ 購読した型と流れてくる型が合わない）
        # で **MPPI ノードが走行中に死んだ**（関門B・0周）。
        # 使わない機能の購読を残してはいけない。
        if self._use_bt_tactics:
            self.create_subscription(
                Float32, "/bt_navigator/applied_offset", self._on_bt_offset, 1)
            self.create_subscription(
                Bool, "/control/overtake_active", self._on_bt_overtake, 1)
            # ⚠️ MPC は**相対名**（先頭スラッシュ無し）で購読している。
            #    絶対名にすると名前空間の解決が変わり、別のトピックに繋がりうる。
            self.create_subscription(
                Trajectory, "planning/scenario_planning/trajectory",
                self._on_bt_traj_speed, traj_qos)
        self.get_logger().info(f"参照軌道の購読先: {traj_topic}")
        self.create_subscription(
            V2XVehiclePositionArray, "/v2x/vehicle_positions", self._on_v2x, 1)
        # 後退脱出中は MPPI を降ろす。後退は mpc_controller が bt_navigator の要求で
        # 代行しており、MPPI が横に出そうとすると復帰動作と喧嘩する（1位チームも
        # 「内蔵の前進ピボットが外部の後退と競合して楔を悪化させた」と記録している）。


        # 【出力先はスタックで決まる・2026-08-21】CONTROL_STACK=mppi では MPPI が
        # 唯一の追従器なので、セレクタを挟まず車のトピックへ直接出す。
        # 従来の hybrid 構成（USE_MPPI + control_selector）では専用トピックへ出す。
        _topic = ("/control/command/control_cmd" if self._sole_controller
                  else "/control/command/control_cmd_mppi")
        self._cmd_pub = self.create_publisher(AckermannControlCommand, _topic, 1)
        # 脱出の実行係が使う口（core/escape_executor.py の契約）。
        self._command_pub = self._cmd_pub
        self._gear_pub = self.create_publisher(GearCommand, "/control/command/gear_cmd", 1)
        self._suppress_gear = False
        self._init_escape()
        # 【★M3 短い回復・2026-08-30】後退の基本距離と上限を env で振れるように（既定は従来値 3.0/5.0）。
        # 1 位チームは 4 秒で検知・空きの方へ 2 m・最大 3 回。ghost の停止版で復帰秒を測って決める。
        self.REVERSE_MAX_DISTANCE = float(self.declare_parameter("escape_rev_dist_m", 3.0).value)
        self.REVERSE_DIST_CAP = float(self.declare_parameter("escape_rev_cap_m", 5.0).value)
        # ★後退の後方確認（§41・2026-09-03 のルール変更）。既定 0.0 ＝ OFF で従来と同一。
        # 1.0 以上にすると、後方 escape_rear_guard_m 以内に車が居るときだけ
        # 「当たる手前まで」に後退距離を切り詰める（居ないときは一字一句従来どおり）。
        self.ESCAPE_REAR_GUARD_M = float(
            self.declare_parameter("escape_rear_guard_m", 0.0).value)
        self.ESCAPE_REAR_MIN_M = float(
            self.declare_parameter("escape_rear_min_m", 0.3).value)
        # ★M2（2026-09-10）: 後退の向き直し(`ESCAPE_REV_DIR_STEER`)を**型で絞る**。
        # 空文字＝従来どおり全型。"wall" なら壁型のときだけ。分類器 OFF なら絞らない。
        self.WEDGE_REV_DIR_KINDS = str(
            self.declare_parameter("wedge_rev_dir_kinds", "").value or "")
        # ★分類器の閾値を振れるようにする（2026-09-10 §102.38）。
        # これまで mixin のクラス定数で**declare が無く、env でも launch でも振れなかった**＝
        # A/B できなかった。§102.24 で「窓内の最小 × **0.8 m**」がオフライン集計を再現すると
        # 分かっており、閾値の特異度を調べる場面が M2 で来る。既定は従来値なので挙動は不変。
        self.WEDGE_WALL_M = float(self.declare_parameter("wedge_wall_m", 0.5).value)
        self.WEDGE_RIVAL_M = float(self.declare_parameter("wedge_rival_m", 3.0).value)
        self.WEDGE_INTENT_CAP_MPS = float(
            self.declare_parameter("wedge_intent_cap_mps", 0.5).value)
        # ★V2X の伝送遅延補償（§0.4c-3）。0.0 ＝ OFF＝従来どおり受信時刻で差分・外挿なし。
        # 値は外挿の上限 [s]（stamp が壊れていても暴走しないための蓋）。0.3 程度が妥当。
        self.V2X_LATENCY_COMP = float(
            self.declare_parameter("v2x_latency_comp_s", 0.0).value)
        self._v2x_lag = 0.0
        # ★停止保持（安全ゲート 1）の距離[m]。0.0 で無効（既定・従来と同一）
        self._escape_hold_stopped_m = float(
            self.declare_parameter("escape_hold_stopped_m", 0.0).value)
        # ★停止保持の時間上限[s]（§80・既定0=無制限＝従来と同一）。超えたら脱出へ。
        self._escape_hold_max_sec = float(
            self.declare_parameter("escape_hold_max_sec", 0.0).value)
        self._hold_since = None
        self._escape_hold = False
        # 【★ピット出口モード・2026-08-30 安全ゲート 3】既定 OFF（trigger 0.0）。
        # 発進位置が参照線から pit_exit_trigger_m 以上離れているときだけ、埋め込みの経路
        # （pit_exit_wps "x,y;x,y;…"）を参照線にして SDF/走路境界を外し、pit_speed_mps で
        # 最終点の pit_exit_done_m 以内に入るまで走る。レースのグリッドは参照線上なので開かない。
        self._pit_trigger_m = float(self.declare_parameter("pit_exit_trigger_m", 0.0).value)
        self._pit_wps_str = str(self.declare_parameter("pit_exit_wps", "").value)
        self._pit_speed = float(self.declare_parameter("pit_speed_mps", 2.5).value)
        # 【★開けた場所の誘導速度・2026-09-07 §83 test5】0＝pit_speed と同じ。>0 なら壁点群 SDF が自車・前方とも
        # 4.0 m より遠いときの目標速度。test3 のスロット（壁 1.3-2.9 m）は従来の pit_speed のまま、
        # test5 の合流路（壁 9-15 m）だけ速く走る（1.2 m/s だと 25 m の合流に 23 秒かかり 120 秒の枠を圧迫）。
        self._pit_speed_open = float(self.declare_parameter("pit_speed_open_mps", 0.0).value)
        # 【★誘導路 PP の舵上限・§84】0＝本線 cfg.delta_max。レース既定 32° のままだと test3 のスロットで舵が足りず
        #   入口の前右隅が当たる（raceG_1）。PP は幾何学的追従なので車両の可動範囲（36.7°）を使ってよい。
        self._pit_delta_max = math.radians(float(self.declare_parameter("pit_delta_max_deg", 0.0).value))
        # 【★低速先頭車の tick だけ MPPI の SDF 壁 margin を緩める・§84】0＝従来。レース既定 1.3 だと停止車の横へ
        #   出る余地が壁コストで潰れ、相手コストとの板挟みで 0.1-0.3 m/s に落ちる（raceG_2 test5 car4）。
        self._stopped_sdf_margin = float(self.declare_parameter("stopped_sdf_margin", 0.0).value)
        self._pit_done_m = float(self.declare_parameter("pit_exit_done_m", 2.0).value)
        self._pit_half_width = float(self.declare_parameter("pit_half_width_m", 1.0).value)
        # 【★ピット判定の再武装・2026-09-07 §75】既定 0.0 ＝ OFF（従来と同一・1 回だけ判定）。
        # >0 なら位置がその距離を 1 tick で跳んだとき（＝安全ゲート all 実行のシナリオ間テレポート）
        # に判定をやり直す。クラウド Practice は 6 シーンを 1 セッションで回すため、1 回だけの判定
        # では test1 のスポーンで消費されて test3 のピット発進が裸になる（§74 の真因）。
        # レースにテレポートは無いので、レース挙動には届かない値でもゲート専用（既定 OFF）とする。
        self._pit_rearm_m = float(self.declare_parameter("pit_rearm_jump_m", 0.0).value)
        # 【★発進位置で武装・2026-09-07 §83 test4】既定 0.0 ＝ OFF（従来と同一＝参照線からの距離だけ）。
        # >0 なら、発進位置が参照線の上（距離 < trigger）でも、いずれかの誘導路の**始点から
        # この距離以内**ならピット出口モード（誘導路追従）に入る。安全ゲート test4 は参照線上
        # (0.6 m) から発進するので線距離では武装できず、停止車 3 台の間を MPPI の素の回避で
        # 中心間 1.0-1.4 m（車幅 1.30）で掠めて P/F が運任せだった（§83）。
        # レースのグリッドはどの誘導路の始点からも 38 m 以上離れているので開かない。
        self._pit_start_near_m = float(self.declare_parameter("pit_start_near_m", 0.0).value)
        # 【★シーン切替で状態を初期化・2026-09-07 §83】既定 0.0 ＝ OFF（従来と同一）。>0 なら位置が
        # 1 tick でこの距離を超えて跳んだとき（安全ゲート all のシナリオ間テレポート）に、戦術層
        # （RaceTactics: 追い越し状態・ゲートのラッチ・膠着タイマ）・脱出の実行係（streak・冷却・
        # 後退中）・停止保持タイマを初期値へ戻す。BT 側は bt_navigator の scene_jump_m が同じ契機で
        # 初期化する。利用者の指摘「スポーンされたときに状態を初期化できないの？」（§83）。
        # レースにテレポートは無いので、レース挙動には届かない（既定 OFF のまま）。
        self._scene_jump_m = float(self.declare_parameter("scene_jump_m", 0.0).value)
        self._scene_last_xy = None
        self._scene_epoch = 0
        self._pit_use_sdf = bool(int(self.declare_parameter("pit_use_sdf", 0).value))
        # 【★壁点群から SDF・2026-09-07 §82】占有格子はピット全域が「壁」で距離中央 0.00 m＝壁が
        # 見えない（p4S1 陽性対照）。メッシュ由来の実効壁点群（env/pit/pit_walls_xy.npy・§75.2）
        # を 0.1 m 格子に落として SDF を作る。空文字＝占有格子（従来）。pit_sdf_margin 0＝cfg の値。
        self._pit_walls_file = str(self.declare_parameter("pit_walls_file", "").value)
        self._pit_ignore_escape = bool(int(self.declare_parameter("pit_ignore_escape", 0).value))
        # 【★ピット器の舵探索幅・2026-09-07 §82】0＝本線 cfg と同じ。本線側を test4 用に広げても
        # （sigma 0.15）、ピット器は狭い探索で経路を精密に追う（t3d: 低速×広探索で向きが 30° 暴れて入口で接触）。
        self._pit_sigma_steer = float(self.declare_parameter("pit_sigma_steer", 0.0).value)
        # 【★ピット中の追従器・2026-09-07 §82】0＝MPPI（従来）／1＝Pure Pursuit。MPPI ピット器は
        # 6 条件（壁コスト有無・回廊 0.4/1.2・探索幅 狭/広）すべてで舵 1-3°・線から 1 m・0.2 m/s の
        # 低速病理（地平が短く舵の利得がコストに出ない→切らずに減速）。線に乗ることが構造的に
        # 保証される幾何学的追従へ。壁点群 SDF は前方の壁が近いときの減速だけに使う。
        self._pit_follow = int(self.declare_parameter("pit_follow", 0).value)
        self._pit_pp_lookahead = float(self.declare_parameter("pit_pp_lookahead_m", 1.5).value)
        self._pit_sdf_margin = float(self.declare_parameter("pit_sdf_margin", 0.0).value)
        self._pit_last_xy = None
        # 【★G: 壁押し付けカット・2026-09-07 §76】実機用差分（F1 のみ ON・既定 0.0=OFF）。
        # 実機は壁に当たったままアクセルを踏み続けると再起不能（案内 PDF）。接触センサは無いので
        # 代理検知＝「正のアクセル指令が wall_cut_accel を超えたまま速度ほぼ 0 が push_sec 継続」。
        # 検知したら cut_sec だけアクセルを 0 以下へ切り、**即復帰**（切りっぱなしは
        # 「理由なき停止」の反則・§58）。再発火には再び push_sec の押し付けが要る＝自然な冷却。
        self._wall_cut_push_sec = float(self.declare_parameter("wall_cut_push_sec", 0.0).value)
        self._wall_cut_sec = float(self.declare_parameter("wall_cut_sec", 0.5).value)
        self._wall_cut_accel = float(self.declare_parameter("wall_cut_accel", 0.3).value)
        # ★2026-09-10 §102.31: **一度でも動くまで G を武装しない**。
        # グリッドで発進を待つ間、車は静止したまま加速指令 +2.0 を出し続ける。これは G の
        # 検知条件（正のアクセル>accel かつ |v|<0.15 が push_sec 継続）と**完全に一致**するので、
        # 実測では発火の **97.7% がレース開始前**（中央 −15.6 s・p90 −3.7 s）だった。
        # 害も実測: 停止→発進が **+0.50 s 遅れる**（＝`wall_cut_sec` ちょうど 1 回分。
        # 帰無ペアの差 0.1 s に対し雑音の 5 倍）。実機は 7 分の走行の入口で 0.5 秒を失う。
        # 0.0 にすると従来どおり（最初から武装）。
        self._wall_cut_arm_speed = float(
            self.declare_parameter("wall_cut_arm_speed", 0.5).value)
        self._wall_cut_armed = (self._wall_cut_arm_speed <= 0.0)
        self._push_since = None
        self._wall_cut_until = None
        self._wall_cut_count = 0
        # 【★忍び足・2026-09-07 §75】既定 0.0＝OFF（ゲート専用）。停止が crawl_after_sec 続き
        # 戦術層の cap が crawl_speed 未満のとき、cap を crawl_speed へ持ち上げる。
        # 進むかどうかの判断は MPPI の障害物コスト＋近接広探索に委ねる（本当に塞がっていれば
        # ロールアウトが全部高コストになり動かない）。test6 型「密集の隙間を縫う」用。
        self._crawl_after = float(self.declare_parameter("crawl_after_sec", 0.0).value)
        self._crawl_speed = float(self.declare_parameter("crawl_speed_mps", 0.0).value)
        self._stopped_since = None
        # 【★静的障害物リスト・2026-09-07 §75】"x,y;x,y;…"。既定空＝挙動不変（ゲート専用）。
        self._static_obs = []
        for tok in str(self.declare_parameter("static_obstacles", "").value).split(";"):
            tok = tok.strip()
            if not tok:
                continue
            try:
                sx, sy = (float(v) for v in tok.split(","))
                self._static_obs.append((sx, sy, 0.0, 0.0))
            except ValueError:
                self.get_logger().warn(f"static_obstacles を読めない: {tok!r}")
        # 【★K の自動調整・2026-08-30 T10 候補】adapt_k_default 0 ＝ 無効（num_samples 固定・従来と同一）。
        # >0 なら起動時に K をその値にし、solve 時間の窓で {min..max} の段を上下する（core/adapt_k.py）。
        self._adapt_k_default = int(self.declare_parameter("adapt_k_default", 0).value)
        self._adapt_k_min = int(self.declare_parameter("adapt_k_min", 256).value)
        self._adapt_k_max = int(self.declare_parameter("adapt_k_max", 768).value)
        self._adapt_k_down_ms = float(self.declare_parameter("adapt_k_down_ms", 20.0).value)
        self._adapt_k_up_ms = float(self.declare_parameter("adapt_k_up_ms", 10.0).value)
        # 段は 256/384/512/768 を min..max で切る（384 は往復防止の中間段・実測でローカル 3 台はここに落ち着く）
        self._adapt_k_levels = tuple(v for v in sorted({256, 384, 512, 768, self._adapt_k_min, self._adapt_k_max}
                                                       | ({self._adapt_k_default} if self._adapt_k_default > 0 else set()))
                                     if self._adapt_k_min <= v <= self._adapt_k_max) or (self._adapt_k_min,)
        self._solve_recent = []
        self._adapt_k_changes = 0
        self._adapt_k_last_down = -1e9
        if self._adapt_k_default > 0:
            self._cfg.num_samples = int(self._adapt_k_default)
            self.get_logger().info(
                f"🎛️K 自動調整 有効: 開始 K={self._adapt_k_default} 段={self._adapt_k_levels} 下げ p95>{self._adapt_k_down_ms:.0f}ms(60 本)・上げ p95<{self._adapt_k_up_ms:.0f}ms(300 本)")
        self._pit_active = False
        self._pit_checked = False
        self._mppi_race = None
        self._mppi_pit = None
        # 【★脱出の後退方向・2026-08-29】クラス定数を ROS パラメータで上書きする。
        # ⚠️ 定数のままだと env から動かせない（C 前半を配線し忘れて1本無駄にした）。
        self.ESCAPE_REV_DIR_STEER = float(
            self.declare_parameter("escape_rev_dir_steer", 0.0).value)
        # ★楔の型の判定（§102.16）。0.0 で無効＝分類もログも出さない（従来と一字一句同じ）。
        # >0 で「意図した停止 / 壁型 / 挟まれ型 / 不明型」を毎回の脱出でログに残す。
        # ⚠️ この段階では**分類とログだけ**で、脱出の挙動は 1 bit も変えない。
        self.WEDGE_CLASSIFY = float(
            self.declare_parameter("wedge_classify", 0.0).value)
        self.WEDGE_INTENT_MAX_SEC = float(
            self.declare_parameter("wedge_intent_max_sec", 5.0).value)
        # 【空振りの前進相を待たずに後退へ返す・2026-08-25】0.0 で無効（従来動作）。
        # 詳細は core/escape_executor.py の ESCAPE_FWD_STALL_SEC のコメント。
        self.ESCAPE_FWD_STALL_SEC = self.declare_parameter(
            "escape_fwd_stall_sec", 0.0).value
        self.ESCAPE_FWD_STALL_M = self.declare_parameter(
            "escape_fwd_stall_m", 0.10).value
        # 【★実機のストール保護・2026-09-11 §6.6】脱出中に動けない秒数で指令を切って休む。0.0 で無効
        self.ESCAPE_STALL_CUT_SEC = float(self.declare_parameter("escape_stall_cut_sec", 0.0).value)
        self.ESCAPE_STALL_REST_SEC = float(self.declare_parameter("escape_stall_rest_sec", 2.0).value)
        self.ESCAPE_STALL_V_MPS = float(self.declare_parameter("escape_stall_v_mps", 0.15).value)
        # 【後退距離のエスカレーションを止められるようにする・2026-08-25】既定 0.6 ＝従来。
        # `streak` は「前回の脱出終了から一定秒以内に次が始まった」だけで +1 されるので
        # （失敗の判定ではない）、楔が連発すると**無条件に後退が伸びる**。
        # 実測: 空振りした前進相の直前の後退は 2.11-3.86m、成功した前進相の直前は 0.24-0.69m。
        # ＝ 長い後退が次の前進を殺している疑い。0.0 で上限 3.0m 固定。
        # 【★2026-08-25 既定 0.6 → 0.0（上限 3.0m 固定）】**害の除去**として出す。
        # (1) `streak` は「失敗」ではなく「**前回の脱出からの間隔**」だけで +1 される（:604-608）。
        #     ＝ 楔が連発すると**無条件に**後退が伸びる。設計意図（失敗回数で伸ばす）と実装が違う。
        # (2) 3.0m 超えはクラウドで実在: run53 **4.20m** / run56 3.88, 3.03m。ローカル固有ではない。
        # (3) **成功した脱出は全部 3.0m 以内**（run60/61 の 2.82-2.95m）＝ 上限固定は成功例を1つも削らない。
        # (5) ★ **設計目的が既に消えている。** エスカレーションの理由は「舵で向きを変えるのは危険なので
        #     **距離で回頭を稼ぐ**」（:141-158・Δψ = s·tan(δ)/L）だったが、`escape_reverse_heading_scale: 0.0`
        #     （racing.yaml:711・リリース 1fffd79e）で**後退の舵を殺してある**。
        #     ＝ Δψ = s·tan(0)/L = **0**。いくら下がっても回頭は1度も戻らない。遠くへ行くだけ。
        # ⚠️ (4)「長い後退が空振りを作る」（空振り相の直前REV 2.11-3.86m 対 成功相 0.24-0.69m）は
        #    **相関であって因果ではない**（「出られない場所だから後退が長い」を切れない）ので根拠から外す。
        # ⚠️ 前科 [[reverse_abort_caused_the_wedge]] は「**必要な後退を削った**」話（5.1→1.6m）で別物。
        # ⚠️ ローカルでは検証できなかった（3回試して全部空振り。詳細は下の「検証の記録」）。
        #    **継続評価**: クラウドで 脱出エピソード当たりの v<1 秒 / 同一エピソード内の脱出連発が
        #    伸びたら戻す（3.0m では足りない深い楔があった、ということになる）。
        # ⚠️【★2026-08-26 戻した】0.0（上限3.0m固定）で出したが、**事前登録した戻し条件が発動**した。
        #   run70（JST 04:18・382.3秒）: s=28-46 で **76.6秒**。3周目に d3 が s≈35 で停止（0.1-0.4m/s）、
        #   その後ろ 1.0-2.0m で詰み、d2 も来て挟まれた。同一エピソード内で**脱出 8回・streak 6**、
        #   後退は 1.0-2.5m（**上限 3.0 で頭打ち**）・前進は 0.4-2.0m。
        #   比較: run53（エスカレーション有効）は同じ「停止車の後ろ」型を **後退 4.20m** で 14秒で抜けている。
        #   ＝ **止まった車の楕円（縦 2.6m）の外へ出るには 3.0m では足りない場面が実在する。**
        # ⚠️ 「設計目的（距離で回頭を稼ぐ）は消えている」という出したときの根拠は**今も正しい**が、
        #    回頭とは別に「**楕円の外へ出るだけの距離**」が要る、という見落としがあった。
        #    ＝ 根拠が間違っていたのではなく、**根拠が不完全**だった。
        self.REVERSE_DIST_ESCALATE = self.declare_parameter(
            "reverse_dist_escalate", 0.6).value
        self.create_subscription(
            Float32MultiArray, "/control/mpc/escape_command",
            self._escape_command_callback, 1)
        # 【専用トピックへ分離・2026-08-11 実測で修正】
        # 以前は "/control/overtake_active" に出していたが、そこは
        # bt_navigator_node.cpp:368 も publish している（MPC の overtake_mode 用）。
        # control_selector は engage をそこで受けていたため、**BT の追い越し状態が
        # 変わるたびに制御器が MPPI へ飛んでいた**。実測(1台走行・他車ゼロ):
        #     MPPI は engaged=False 稼働率0.0% と報告しているのに
        #     control mode -> MPPI / -> NMPC が各441回（約63秒で882回 ≒ 7Hz の振動）
        # 制御器の切替は MPPI 自身の判断だけで決めるべきなので、口を分ける。
        self._engage_pub = self.create_publisher(Bool, "/control/mppi_engaged", 1)
        # 【★ピット経路の可視化・2026-09-07 §82】利用者「RViz にピット経路が出ない」。ピット ON 時に
        # 1 回 publish（transient_local なので後から開いた RViz にも届く）。
        self._pit_path_pub = self.create_publisher(
            Path, "/control/mpc/pit_path",
            _PitQoS(depth=1, durability=_PitDur.TRANSIENT_LOCAL))
        self._pit_dbg_t = 0.0

        # ★閉じた折れ線の末尾の複製点を落とす閾値（中央点間隔に対する比）。0.0 で無効＝従来。
        self._closed_line_fix = float(
            self.declare_parameter("closed_line_fix", 0.5).value)
        # ★出力側の舵レート上限[rad/s]。0.0 で無効（挙動不変）。
        # ⚠️ 宣言は必ずここ（__init__）で。購読コールバックの中で declare すると
        #    2 度目に ParameterAlreadyDeclaredException でノードが死ぬ。
        self._out_steer_rate = float(
            self.declare_parameter("out_steer_rate", 0.0).value)
        self._out_steer_prev = None
        self._out_steer_t = None

        self.create_timer(1.0 / max(self._rate, 1.0), self._tick)
        self.get_logger().info(
            f"MPPI controller ready (K={cfg.num_samples}, N={cfg.horizon}, "
            f"rate={self._rate}Hz)")

    # ------------------------------------------------------------------
    def _on_odom(self, msg):
        self._odom = msg

    def _on_v2x(self, msg):
        """V2X は位置しか持たないので、ID ごとに差分して速度を作る。

        自車の除外は bt_navigator と同じ規約: ego_vehicle_id が指定されていればそれ、
        空なら自車位置から 0.5m 以内の点。
        """
        now = self.get_clock().now().nanoseconds / 1e9
        ego = None if self._odom is None else self._odom.pose.pose.position
        # 【★V2X の伝送遅延・2026-09-03】運営が **100-200ms の遅延**を入れた（台帳 §0.4c-3）。
        # 受信時刻で差分すると (a) 位置が 0.8-1.6m 古いまま使われ（カプセル margin と同じ桁）、
        # (b) 遅延のばらつきが速度推定に偽の加減速を乗せる。
        # メッセージは観測時刻を持っている（`std_msgs/Header header  # 観測時刻 (stamp)`）ので、
        #   ・dt を **stamp の差**で取る → ジッタが消える
        #   ・位置を **(now − stamp) ぶん外挿** → 遅延が消える
        # 既定 0.0 ＝ OFF で従来と一字一句同じ（受信時刻・外挿なし）。
        # 陽性対照: `_v2x_lag` は旧環境 ≒0 → 更新版で 100-200ms が出るはず。
        # 出なければ stamp は使えない＝この処置を捨てる。
        obs_t, self._v2x_lag, extra = v2x_latency.resolve(
            msg, now, self.V2X_LATENCY_COMP)
        rivals = []
        for v in msg.vehicles:
            vid = v.vehicle_id
            x, y = float(v.position.x), float(v.position.y)
            if self._ego_vehicle_id and vid == self._ego_vehicle_id:
                continue
            if (not self._ego_vehicle_id and ego is not None
                    and math.hypot(x - ego.x, y - ego.y) < 0.5):
                continue
            vx = vy = 0.0
            prev = self._v2x_prev.get(vid)
            if prev is not None:
                dt = obs_t - prev[2]
                # 位置飛びと同一スタンプは捨てる（速度が発散して幻の脅威になる）
                if 1e-3 < dt < 1.0 and math.hypot(x - prev[0], y - prev[1]) < 5.0:
                    vx = (x - prev[0]) / dt
                    vy = (y - prev[1]) / dt
                else:
                    vx, vy = self._v2x_vel.get(vid, (0.0, 0.0))
            # 差分速度は荒いので一次で均す
            ovx, ovy = self._v2x_vel.get(vid, (vx, vy))
            vx, vy = 0.5 * ovx + 0.5 * vx, 0.5 * ovy + 0.5 * vy
            self._v2x_vel[vid] = (vx, vy)
            # ⚠️ 帳簿には**観測されたままの位置**を残す（外挿した点を次の差分に使うと
            #    速度が自分自身で増幅する）。外挿は出力にだけ効かせる。
            self._v2x_prev[vid] = (x, y, obs_t)
            rivals.append((x + vx * extra, y + vy * extra, vx, vy))
        self._rivals = rivals


    def _wall_cut_update(self, accel: float, v: float, now_s: float) -> float:
        """★G: 壁に押し付けたまま空転していたら、短時間だけアクセルを切る。

        判定だけを持つ純関数に近い形にしてある（ROS に触るのはログ 1 行だけ）。
        `test_wall_cut_arm.py` が武装の門と本来の検知の両方を固定する。

        ⚠️ **武装の門（§102.31・2026-09-10）**: 一度でも動くまで検知しない。
        グリッドで発進を待つ間、車は静止したまま加速指令 +2.0 を出し続けるので、
        門が無いと検知条件と完全に一致してしまう（実測: 発火の **97.7% が開始前**・
        停止→発進が **+0.50 s 遅れる**＝`wall_cut_sec` ちょうど 1 回分）。
        """
        if self._wall_cut_push_sec <= 0.0:
            return accel
        if not self._wall_cut_armed:
            if abs(v) > self._wall_cut_arm_speed:
                self._wall_cut_armed = True
            else:
                self._push_since = None          # 待っている間に貯めない
                return accel
        pushing = (accel > self._wall_cut_accel) and (abs(v) < 0.15)
        if pushing:
            if self._push_since is None:
                self._push_since = now_s
        else:
            self._push_since = None
        if self._wall_cut_until is not None and now_s < self._wall_cut_until:
            return min(accel, 0.0)
        if (self._push_since is not None
                and (now_s - self._push_since) > self._wall_cut_push_sec):
            self._wall_cut_until = now_s + self._wall_cut_sec
            self._push_since = None
            self._wall_cut_count += 1
            self.get_logger().warn(
                f"🧱G: 押し付け検知（accel>{self._wall_cut_accel:.1f} が "
                f"{self._wall_cut_push_sec:.1f}s・v≈0）→ {self._wall_cut_sec:.1f}s だけ"
                f"アクセルを切る（{self._wall_cut_count} 回目）")
            return min(accel, 0.0)
        return accel

    def _on_traj(self, msg):
        """参照経路を作る。素の軌道をそのまま使う（横にずらしてもらう必要はない）。

        毎回作り直すと最近傍格子の再構築が重いので、点の数と代表点が変わったときだけ。
        """
        if not msg.points:
            return
        n = len(msg.points)
        sig = (n,
               round(msg.points[0].pose.position.x, 1),
               round(msg.points[n // 2].pose.position.x, 1))
        if sig == self._ref_built_from:
            return
        x = np.array([p.pose.position.x for p in msg.points])
        y = np.array([p.pose.position.y for p in msg.points])
        # 【★閉じた折れ線の末尾の複製点を落とす・2026-09-09】0 で従来（挙動不変）。
        # 参照線 CSV は「閉じた折れ線の末尾に先頭点を繰り返す」表記で、公式ファイルは
        # 末尾行が先頭行の**完全な複製**（座標も psi も同一・距離 0.0000 m）。データは正しい。
        # ところがここは繰り返された点を**独立した waypoint として扱い**、長さ 0（公式）
        # または 0.085 m（我々の t48）の退化した区間で接線を取っていた。結果、
        # **1 点だけ向きが 94-127° 狂う**（公式 raceline_awsim_30km は 127.0°）。
        # 実害: その点の走路幅が「左右 6.1 m ずつ」＝**幅 12.2 m の嘘**（法線が走路に
        # 沿って飛びレイが壁に当たらない。実際は 4.1+2.3=6.4 m）。曲率も跳ぶので
        # 下の `ds` 下限 0.3 と `kappa` クランプ ±0.575 は**この 1 点のための対症療法**。
        # 落とすと: 他の点の psi/ub/lb は**1 つも変わらず**（実測）、クランプ発火 2→0、
        # ds 下限発火 1→0。⚠️ C++ 側（bt_navigator）は配列末尾でインデックスを 1 つ
        # 戻しており元々正しい。踏んでいたのは Python 側だけ。
        if self._closed_line_fix > 0.0 and len(x) >= 4:
            _sp = float(np.median(np.hypot(np.diff(x), np.diff(y))))
            _cl = float(np.hypot(x[0] - x[-1], y[0] - y[-1]))
            if _sp > 1e-6 and _cl < self._closed_line_fix * _sp:
                x, y = x[:-1], y[:-1]
                n = len(x)
                self.get_logger().warn(
                    f"🔁閉じた折れ線: 末尾点が先頭点の複製（{_cl:.4f} m < "
                    f"{self._closed_line_fix:.2f}×中央間隔 {_sp:.3f} m）なので落とした → {n} 点")
        # 【姿勢は点列から作る・2026-08-01】軌道点のクォータニオンを使うと、bt_navigator が
        # 経路を横にずらしたときに姿勢が元のままだったり、生成元が埋め忘れていたりして
        # 方位誤差が丸ごと壊れる（実測で head が常に±3rad付近になり、engage が解除条件
        # |head|<0.25 を永久に満たさなくなった）。位置だけは必ず正しいので幾何から作る。
        psi = np.arctan2(np.diff(y, append=y[0]), np.diff(x, append=x[0]))
        ds = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
        s = np.concatenate([[0.0], np.cumsum(ds)[:-1]])
        dpsi = np.diff(psi, append=psi[0])
        dpsi = (dpsi + np.pi) % (2 * np.pi) - np.pi
        # ⚠️【継ぎ目で κ が156倍に跳ねる・2026-08-23 実測】参照線の点間距離は
        # 中央 0.997m だが、**折り返し(index 349)だけ 0.085m** しかない。
        # 下限 1e-3 では割り算が爆発し、そこで **κ=20.332**（ゲートは 0.13）。
        # 追い越しは 12m 窓の最大 κ で判定するので、**スタートライン前後12mは
        # 追い越しが常に禁止**されていた（コースの3.5%）。
        # 下限を実際の点間距離の桁（0.3m）にすれば消える。
        kappa = dpsi / np.maximum(ds, 0.3)
        # ⚠️ ds の下限だけでは足りない。**継ぎ目では dpsi 自体が跳ねる**
        # （既知: 参照線の最終行は接線が94度誤り）。実測で index 348/349 の2点だけが
        # κ=5.79 と物理的に不可能な値になる。舵の上限32度から
        #     最小旋回半径 R = L/tan(32°) = 1.740m → **κ_max = 0.575**
        # なのでそこでクランプする。クランプ後は κ>0.13 が 81点(23%) で、
        # **スタートライン前後12mの追い越し禁止が消える**（コースの3.5%）。
        kappa = np.clip(kappa, -0.575, 0.575)
        # 【走路幅は占有格子から実測する・2026-08-01】
        # 当初は定数 2.2m を置いていたが、それだと側方の余裕が常に
        # 2.2 - clearance(0.85) = 1.35m と一定になり、追い越しの幅チェックが
        # 「毎回 1.35m しか無い」と答えて機能しなかった（実測ログの
        # `見送り[幅不足 1.35/2.50]` が全件同じ値だった）。境界コスト w_bound も
        # 左右対称の嘘の幅で効いてしまう。参照線は走路中央ではないので、
        # 実測すると左右で大きく違う。
        ub, lb = self._measure_track_width(x, y, psi)
        t0 = time.perf_counter()
        ref = ReferenceArrays(x, y, psi, kappa, s, ub, lb,
                              _NearestWaypointGrid(x, y, 0.25))
        # ⚠️ `out_steer_rate` の declare は **__init__ へ移した**（2026-09-09）。
        # ここは購読コールバックなので、参照経路の署名が変わって 2 度目に入ると
        # ParameterAlreadyDeclaredException でノードごと落ちる。`pit_close_sigma` で
        # 同じ罠を踏んで has_parameter ガードを入れてあるのに、ここだけ残っていた。
        self._out_steer_prev = None
        self._out_steer_t = None
        self._mppi = MPPI(self._cfg, ref)
        # ★M1: 距離場を1回だけ作って渡す。起動ログが陽性対照（格子と距離の分布）。
        if self._cfg.w_sdf > 0.0 and self._map is not None:
            try:
                info = self._mppi.set_sdf(self._map.data, self._map.resolution,
                                          self._map.origin[0], self._map.origin[1])
                self.get_logger().info(
                    f"★SDF 壁コスト 有効 w={self._cfg.w_sdf} margin={self._cfg.sdf_margin} "
                    f"格子={info['shape']} 解像度={info['res']:.3f}m "
                    f"距離 中央{info['d_median']:.2f}m 最大{info['d_max']:.2f}m")
                # ★T9: 戦術層の幅ゲートにも同じ距離場を渡す（sdf_room_m>0 のときだけ効く）
                if self._tactics.cfg.sdf_room_m > 0.0:
                    self._tactics.set_wall_fn(self._mppi.disc_wall_dist)
                    self.get_logger().info(
                        f"★SDF 幅ゲート 有効 sdf_room={self._tactics.cfg.sdf_room_m:.2f}m")
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f"⚠️SDF の構築に失敗（壁コストは無効）: {e}")
        elif self._cfg.w_sdf > 0.0:
            self.get_logger().error("⚠️w_sdf>0 だが占有格子が無い＝**壁コストは効かない**")
        self._ref_built_from = sig
        self.get_logger().info(
            f"MPPI 参照経路を再構築: {n} 点 ({1e3*(time.perf_counter()-t0):.0f}ms)")
        # ★ピット出口モード: 参照線が差し替わっても pit 中なら pit の器を使い続け、
        #   pit でなければ発進判定をやり直す（最初の参照が短い局所経路だった場合に備える）
        if self._pit_active:
            self._mppi_race = self._mppi
            self._mppi = self._mppi_pit
        else:
            self._pit_checked = False

    # ------------------------------------------------------------------
    def _measure_track_width(self, x, y, psi):
        """占有格子から、参照線の左右の空き距離を実測する。

        参照線は走路の中央ではないので左右で大きく違う。定数で置くと
        「側方の余裕が常に同じ」になり、追い越しの幅チェックも境界コストも嘘になる。

        法線方向へ一定刻みで進み、最初に占有セルへ当たるまでの距離を取る。
        ReferencePath._compute_width と同じことをしているが、全 waypoint を
        numpy で一括処理する（1点ずつのレイマーチは実測 247ms かかる）。
        """
        if self._map is None:
            return np.full_like(x, 2.2), np.full_like(x, -2.2)
        m = self._map
        step = m.resolution
        n_steps = int(self._max_width / step) + 1
        d = (np.arange(1, n_steps + 1) * step)[None, :]        # [1, S]
        out = []
        for sign in (+1.0, -1.0):                              # +1 = 左, -1 = 右
            ang = psi[:, None] + sign * (np.pi / 2.0)
            px = x[:, None] + d * np.cos(ang)
            py = y[:, None] + d * np.sin(ang)
            ix = np.clip(((px - m.origin[0]) / m.resolution + 0.5).astype(int),
                         0, m.width - 1)
            iy = np.clip(((m.height - 1) - (py - m.origin[1]) / m.resolution + 0.5
                          ).astype(int), 0, m.height - 1)
            occupied = (m.data[iy, ix] == 0)                   # 1=free, 0=occupied
            # 最初に占有へ当たった位置。当たらなければ max_width。
            first = np.where(occupied.any(axis=1), occupied.argmax(axis=1), n_steps - 1)
            out.append(d[0][first])
        ub, lb = out[0], -out[1]
        self.get_logger().info(
            f"走路幅を実測: 左 中央値{np.median(ub):.2f}m 最小{ub.min():.2f}m / "
            f"右 中央値{np.median(-lb):.2f}m 最小{(-lb).min():.2f}m")
        return ub, lb

    def _check_prediction(self, state, pred) -> None:
        """ロールアウトの予測位置と、その時刻に実際に居た位置を突き合わせる。

        【なぜ発火数でなくこれを出すのか・2026-08-21】ロールアウトが実車の軌跡を
        予測できていなければ、壁コストも他車コストも「起きない未来」を採点している
        ことになる。オフラインでは較正モデルの誤差が 1秒先 0.12m と分かっているが、
        それは **MPC が運転している間のログ**で測った値で、MPPI 自身が運転している
        区間で成り立つかは別問題（[[steer_wire_to_tire_is_half]] の適用限界）。

        ⚠️ 比較が意味を持つのは **窓の全区間で MPPI が engage している**ときだけ。
           NMPC が運転している間は「MPPIが出すはずだった指令」は実行されないので、
           ずれて当然であり誤差として数えてはいけない。両方を別々に集計する。
        """
        if self._pred_horizon <= 0.0 or pred is None or len(pred) == 0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        # 予測を積む。刻みは rollout_dt なので、地平に一番近い添字を採る。
        k = min(len(pred) - 1, max(0, int(round(self._pred_horizon / self._cfg.rollout_dt)) - 1))
        t_at = now + (k + 1) * self._cfg.rollout_dt
        since = (self._engaged_since.nanoseconds * 1e-9
                 if self._engaged_since is not None else None)
        # 予測を出した時点の方位も持つ。誤差を縦横に分けるため。
        self._pred_q.append((t_at, float(pred[k][0]), float(pred[k][1]),
                             self._engaged, since, float(state[2])))
        # 期限の来たものを実測と比べる
        while self._pred_q and self._pred_q[0][0] <= now:
            t_at, px, py, was_engaged, since, psi0 = self._pred_q.popleft()
            if now - t_at > 0.20:      # 取りこぼした古い予測は捨てる
                continue
            # 【1tickぶんの系統誤差を消す・単体試験で発見】popleft は now>=t_at で
            # 起きるので、素の state と比べると **最大1tick(0.033s)進んだ位置**と
            # 比べることになる。5m/s で 0.17m、7m/s で 0.23m の下駄で、測りたい量
            # （オフライン 1秒先 0.12m）より大きい。前tickの位置と内挿して t_at
            # ちょうどの位置を作る。
            ax, ay = state[0], state[1]
            if self._last_state is not None and now > self._last_t + 1e-6:
                a = (t_at - self._last_t) / (now - self._last_t)
                a = min(1.0, max(0.0, a))
                ax = self._last_state[0] + a * (state[0] - self._last_state[0])
                ay = self._last_state[1] + a * (state[1] - self._last_state[1])
            # 【縦横に分ける・2026-08-21】壁で効くのは横だけ。harness の下限は
            # 総0.31m のうち 縦0.25 / 横0.12 で、**縦が本体**だった。実車でも同じ形なら
            # 「壁の判定に使えるか」の答えは横成分で決まる。
            ex, ey = px - ax, py - ay
            c, s_ = math.cos(psi0), math.sin(psi0)
            err = (math.hypot(ex, ey), abs(c * ex + s_ * ey), abs(-s_ * ex + c * ey))
            whole_window = (was_engaged and self._engaged
                            and since is not None and since <= t_at - self._pred_horizon)
            (self._pred_err_eng if whole_window else self._pred_err_off).append(err)
        # 【累積で持つ・2026-08-21】engage は稼働5%程度しかないので、400件ごとに
        # 両方を捨てると **MPPI運転中の統計が毎回 n=数十で出る**。表示の間隔だけ
        # カウンタで刻み、標本は走行を通して貯める。
        n = len(self._pred_err_eng) + len(self._pred_err_off)
        if n - self._pred_last_report >= 400:
            self._pred_last_report = n
            def stat(a):
                if not a:
                    return "  --"
                v = np.array(a)
                return (f"n={len(v):4d} 総{np.median(v[:, 0]):.2f} "
                        f"[縦{np.median(v[:, 1]):.2f}/横{np.median(v[:, 2]):.2f}] "
                        f"横p90 {np.percentile(v[:, 2], 90):.2f}m")
            self.get_logger().info(
                f"[mppi] 予測誤差@{(k + 1) * self._cfg.rollout_dt:.2f}s "
                f"| MPPI運転中 {stat(self._pred_err_eng)} "
                f"| NMPC運転中 {stat(self._pred_err_off)}")
        self._last_state, self._last_t = (float(state[0]), float(state[1])), now

    def _on_bt_offset(self, msg):
        self._bt_offset = float(msg.data)

    def _on_bt_overtake(self, msg):
        self._bt_overtake = bool(msg.data)

    def _on_bt_traj_speed(self, msg):
        """bt_navigator の最終軌道から速度の天井をもらう（幾何は素の軌道を使う）。

        ⚠️【最近傍点 -> 全点の最大値・2026-08-22 修正】当初は「自車に最も近い点の
        `longitudinal_velocity_mps`」を上限にしていたが、**MPC はそう使っていない**。
        `mpc_controller._trajectory_callback` は

            self._trajectory_speed_cap = max(全点の longitudinal_velocity_mps)

        と**全点の最大値**を取り、速度そのものは `ref_vel.yaml` から決めている。
        コメントに理由が明記されている:
          「bt_navigator は減速・停止の判断を**全点を一律にクランプ**する形で表す。
            点ごとのプロファイルを見ると、素のレースラインは 18.4m/s でどの ref_vel 帯
            よりも速いため、この機構は**不活性になる**。一律クランプだけが通る」

        点ごとに追うと素の速度プロファイルまで拾い、最近傍点が飛ぶと一時的に低い値が入る。
        実測: 最近傍点方式 264.9秒（6周目48.0秒）／自前戦術 259.1秒（異常なし）。
        ＝ **「同じ計画を追う2つの制御器」にするには、MPC と同じ読み方にしなければならない。**
        """
        if not msg.points:
            return
        self._bt_speed_cap = max(float(p.longitudinal_velocity_mps) for p in msg.points)

    def _adapt_k_tick(self, ms: float) -> None:
        """★K の自動調整（core/adapt_k.py の純関数に窓を渡すだけ）。adapt_k_default 0 なら何もしない。"""
        if self._adapt_k_default <= 0:
            return
        self._solve_recent.append(float(ms))
        if len(self._solve_recent) < 60:
            return
        from multi_purpose_mpc_ros.core.adapt_k import next_k
        now = time.perf_counter()
        # 下げた直後 60 秒は上げない（往復防止）。起動直後の負荷（3 台同時起動）でも同じ。
        allow_up = (now - self._adapt_k_last_down) > 60.0
        nk = next_k(self._cfg.num_samples, list(self._solve_recent), self._adapt_k_levels,
                    self._adapt_k_down_ms, self._adapt_k_up_ms, allow_up=allow_up)
        if nk is None:
            if len(self._solve_recent) > 1200:
                del self._solve_recent[:-600]
            return
        old = self._cfg.num_samples
        self._cfg.num_samples = int(nk)       # 解く器は cfg を共有しているので次の solve から効く
        p95 = float(np.percentile(np.asarray(self._solve_recent[-60:]), 95))
        self._solve_recent.clear()            # 変えた直後の窓を混ぜない
        self._adapt_k_changes += 1
        if nk < old:
            self._adapt_k_last_down = now
        self.get_logger().warn(
            f"🎛️K {old}→{nk}（直近 solve p95 {p95:.1f} ms・閾値 下げ>{self._adapt_k_down_ms:.0f}/上げ<{self._adapt_k_up_ms:.0f}・変更 {self._adapt_k_changes} 回）")

    def _pit_groups(self):
        """pit_exit_wps を "|" 区切りの経路群として解釈する（各経路は [(x,y),…]・2 点以上）。"""
        groups = []
        for group in self._pit_wps_str.split("|"):
            pts = []
            rev_m = 0.0
            v_path = 0.0
            for tok in group.split(";"):
                tok = tok.strip().strip("'\"")
                if not tok:
                    continue
                # 【★誘導路ごとの速度・§83】先頭トークン "V2.0" ＝ この経路の目標速度（壁 SDF の減速は従来どおり効く）
                if tok[0] in "Vv" and "," not in tok:
                    try:
                        v_path = float(tok[1:])
                    except ValueError:
                        pass
                    continue
                # 【★後退区間・2026-09-07 §83 test6】先頭トークン "R9.0" ＝ まず 9.0 m 後退してから点列を前進で追う。
                #   点列の 1 点目は発進位置（近さ判定用）、2 点目が後退の到達点、3 点目以降が前進経路。
                if tok[0] in "Rr" and "," not in tok:
                    try:
                        rev_m = float(tok[1:])
                    except ValueError:
                        pass
                    continue
                if "," not in tok:
                    continue
                a, b = tok.split(",")[:2]
                pts.append((float(a), float(b)))
            if len(pts) >= 2:
                groups.append((pts, rev_m, v_path))
        return groups

    def _pit_nearest_group(self):
        """判定時の自車位置に始点が最も近い経路を (距離, 点列) で返す。無ければ None。"""
        ego = getattr(self, "_pit_last_xy", None)
        best = None
        for pts, rev_m, v_path in self._pit_groups():
            d0 = 0.0 if ego is None else math.hypot(pts[0][0] - ego[0], pts[0][1] - ego[1])
            if best is None or d0 < best[0]:
                best = (d0, pts, rev_m, v_path)
        return best

    def _pit_reference(self):
        """埋め込み経路（"x,y;x,y;…"）を 0.5 m で補間して ReferenceArrays にする。幅は ±2.0 m。
        【★複数経路・2026-09-07 §75】"|" 区切りで複数の誘導路を持てる（安全ゲート all 実行で
        シーンごとに別の発進誘導が要るため）。判定時の自車位置に**始点が最も近い**経路を選ぶ。
        "|" を含まない従来入力は 1 経路として同じ動作。"""
        best = self._pit_nearest_group()
        if best is None:
            return None
        if best[0] > 15.0:
            self.get_logger().warn(f"🅿️誘導路: 最寄り始点まで {best[0]:.1f} m ＝ 遠すぎるので使わない")
            return None
        pts = best[1]
        rev_m = float(best[2]) if len(best) > 2 else 0.0
        self._pit_speed_path = float(best[3]) if len(best) > 3 and float(best[3]) > 0.0 else 0.0
        if rev_m > 0.0 and len(pts) >= 3:
            # 後退区間: 2 点目（後退の到達点）へ後ろ向きに進み、以後は 2 点目からの前進経路を追う
            self._pit_rev = {"m": rev_m, "target": pts[1], "start": None, "done": False}
            pts = pts[1:]
        else:
            self._pit_rev = None
        xs, ys = [], []
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.5))
            for i in range(n):
                t = i / n
                xs.append(x0 + (x1 - x0) * t); ys.append(y0 + (y1 - y0) * t)
        xs.append(pts[-1][0]); ys.append(pts[-1][1])
        x = np.array(xs); y = np.array(ys)
        psi = np.arctan2(np.diff(y, append=y[-1] + (y[-1] - y[-2])), np.diff(x, append=x[-1] + (x[-1] - x[-2])))
        ds = np.hypot(np.diff(x, prepend=x[0]), np.diff(y, prepend=y[0]))
        s = np.cumsum(ds)
        n = len(x)
        # 幅 ±1.0 m: ピットの車線は幅 ≈2 m で、±2.0 だと MPPI が角を切って壁の足に当たる（探り G）
        hw = float(getattr(self, "_pit_half_width", 1.0))
        return ReferenceArrays(x, y, psi, np.zeros(n), s, np.full(n, hw), np.full(n, -hw),
                               _NearestWaypointGrid(x, y, 0.25))

    def _scene_reset_check(self, state) -> None:
        """位置が scene_jump_m を超えて跳んだら（シーン切替）、戦術・脱出・停止保持の状態を初期化する（§83）。"""
        if self._scene_jump_m <= 0.0:
            return
        xy = (float(state[0]), float(state[1]))
        v_now = float(state[3])
        now_s = self.get_clock().now().nanoseconds * 1e-9
        last = self._scene_last_xy
        self._scene_last_xy = xy
        # 速度の履歴（0.3 s 窓）: テレポートは速度を 0 に戻すが、自己位置推定が数 tick かけて滑らせるので窓で見る。
        hist = getattr(self, "_scene_v_hist", None)
        if hist is None:
            hist = self._scene_v_hist = []
        hist.append((now_s, v_now))
        while hist and now_s - hist[0][0] > 0.3:
            hist.pop(0)
        v_max_win = max(v for _, v in hist)
        # 相手の跳び（V2X はシーン切替で全車が 20-60 m 移動する・レースでは起きない）
        riv = getattr(self, "_scene_last_rivals", None)
        cur = [(float(r[0]), float(r[1])) for r in (getattr(self, "_rivals", None) or [])]
        self._scene_last_rivals = cur
        rival_jump = 0.0
        if riv and cur and len(riv) == len(cur):
            rival_jump = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(riv, cur))
        if last is None:
            return
        jump = math.hypot(xy[0] - last[0], xy[1] - last[1])
        # ★速度の不連続（0.3 s 以内に 3 m/s 以上落ちて 0 付近。最大減速 3 m/s² でも 0.9 m/s しか落ちない）
        v_drop = (v_max_win - v_now) > 3.0 and v_now < 0.5
        r_jump = rival_jump > 5.0
        if jump <= self._scene_jump_m and not v_drop and not r_jump:
            return
        if jump <= self._scene_jump_m:
            jump = -1.0 if v_drop else -2.0   # ログで区別（-1 速度・-2 相手の跳び）
        self._scene_v_hist = []
        self._scene_epoch += 1
        try:
            # ⚠️ 作り直すと set_wall_fn で渡した壁距離関数が落ち、T9 の SDF 幅ゲートが
            #    **例外も警告も出さずに**以後ずっと無効化される（2026-09-09）。
            #    状態だけ戻して cfg と wall_fn は保つ。
            self._tactics.reset_state()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"⚠️ 戦術層の初期化に失敗: {e}")
        try:
            self._reset_escape_state()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"⚠️ 脱出状態の初期化に失敗: {e}")
        self._hold_since = None
        self.get_logger().warn(
            f"🔄 シーン切替 #{self._scene_epoch}: " + (f"位置が {jump:.1f} m 跳んだ" if jump >= 0 else
                                                  ("速度が 0.3 s で 0 に落ちた" if jump > -1.5 else f"相手が {rival_jump:.1f} m 跳んだ"))
            + " → 戦術・脱出・停止保持の状態を初期化")

    def _update_pit_mode(self, state) -> None:
        """発進時に 1 回だけ判定し、ピット出口モードの出入りで解く器（self._mppi）を入れ替える。"""
        if self._pit_trigger_m <= 0.0:
            return
        # ★再武装（既定 OFF）: シナリオ間テレポート（1 tick で pit_rearm_jump_m 超の跳び）を検知
        # したら判定をやり直す。ピットモード中なら通常の器へ戻してから。
        if self._pit_rearm_m > 0.0 and self._pit_last_xy is not None:
            jump = math.hypot(state[0] - self._pit_last_xy[0], state[1] - self._pit_last_xy[1])
            # ★切替リセットと同じ 0.3 s 窓で見る（§84.7）: 1 tick 比較のままだと自己位置推定が速度を
            #   数 tick かけて落とす場合に再武装が漏れ、次のシーンで誘導路が立たない（raceGR_1 test6）。
            _vh = getattr(self, "_scene_v_hist", None)
            _vmax = max((v for _, v in _vh), default=None) if _vh else None
            _vdrop = _vmax is not None and (_vmax - float(state[3])) > 3.0 and float(state[3]) < 0.5
            if (jump > self._pit_rearm_m or _vdrop) and self._pit_checked:
                if self._pit_active:
                    self._mppi = self._mppi_race
                    self._pit_active = False
                self._pit_checked = False
                self.get_logger().warn(
                    f"🅿️ピット判定を再武装: 位置が {jump:.1f} m 跳んだ（シナリオ切替とみなす）")
        self._pit_last_xy = (float(state[0]), float(state[1]))
        self._pit_last_v = float(state[3])
        if not self._pit_checked:
            self._pit_checked = True
            ref = self._mppi.ref
            k = int(ref.grid.query(np.array([state[0]]), np.array([state[1]]))[0])
            d = math.hypot(state[0] - ref.x[k], state[1] - ref.y[k])
            near = float("inf")
            if self._pit_start_near_m > 0.0:
                ng = self._pit_nearest_group()
                if ng is not None:
                    near = float(ng[0])
            self.get_logger().info(
                f"🅿️ピット出口判定: 参照線まで {d:.1f} m（閾値 {self._pit_trigger_m:.1f}・参照 {len(ref.x)} 点）"
                + (f" 誘導路始点まで {near:.1f} m（閾値 {self._pit_start_near_m:.1f}）"
                   if self._pit_start_near_m > 0.0 else ""))
            if d >= self._pit_trigger_m or near <= self._pit_start_near_m:
                pit_ref = self._pit_reference()
                if pit_ref is None:
                    self.get_logger().error("🅿️ピット出口: 発進が参照線から離れているが経路が無い（pit_exit_wps）")
                    return
                self._mppi_race = self._mppi
                # ★ピット器の舵探索（2026-09-07 §77・利用者「test3 は左に切らない」）:
                # §75 で広探索を 0 に切ったら「左へ切る舵系列が 1 本も生成されず、
                # 壁を避ける解が候補に入らない」＝ test3 で左に切れない真因になった。
                # pit_close_sigma で復活可能に（既定 0.0＝§75 と同じ挙動）。ゲートで 0.15 等。
                import dataclasses as _dc
                # 【★再武装で 2 回目に落ちる・2026-09-07 §82 修正】declare_parameter は 2 度目に
                # ParameterAlreadyDeclaredException を投げ、ノードごと死ぬ（p4S1: test5 で MPPI 停止→
                # test5/6 は指令が出ても 1mm も動かない）。宣言済みなら get で読む。
                if self.has_parameter("pit_close_sigma"):
                    _psig = float(self.get_parameter("pit_close_sigma").value)
                else:
                    _psig = float(self.declare_parameter("pit_close_sigma", 0.0).value)
                _pit_cfg = _dc.replace(self._cfg, close_sigma_steer=_psig,
                                       close_rollout_dt=(0.10 if _psig > 0 else 0.0),
                                       close_speed_mps=3.0, close_gap_m=3.0,
                                       sdf_margin=(self._pit_sdf_margin if self._pit_sdf_margin > 0.0
                                                   else self._cfg.sdf_margin),
                                       sigma_steer=(self._pit_sigma_steer if self._pit_sigma_steer > 0.0
                                                    else self._cfg.sigma_steer))
                self._mppi_pit = MPPI(_pit_cfg, pit_ref)
                # ★ピット器にも壁コスト（SDF）を渡す・2026-09-07 §81（利用者「壁が見えていれば
                # MPPI が探索して進めそう」）: 従来は SDF を渡さず壁が見えないので埋め込み経路を
                # なぞるだけ＝追従誤差でスロット壁を掠っていた（test3 の真因）。壁を見せれば
                # MPPI が自力で壁を避けて探索する。pit_use_sdf=1 で有効（既定 0＝従来）。
                if self._pit_use_sdf and self._cfg.w_sdf > 0.0 and self._pit_walls_file:
                    try:
                        occ, res, ox, oy, n_pts = self._pit_wall_grid(pit_ref)
                        info = self._mppi_pit.set_sdf(occ, res, ox, oy)
                        d_ref = self._mppi_pit._sdf_at(np.asarray(pit_ref.x, dtype=np.float64),
                                                       np.asarray(pit_ref.y, dtype=np.float64))
                        self.get_logger().warn(
                            f"🅿️ピット器に壁コスト有効(壁点群 {n_pts} 点・{res:.2f}m 格子 {info['shape']}) "
                            f"w={self._cfg.w_sdf} margin={_pit_cfg.sdf_margin:.2f} "
                            f"距離中央{info['d_median']:.2f}m 経路上の壁距離 min{float(d_ref.min()):.2f}/中央{float(np.median(d_ref)):.2f}m")
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().error(f"⚠️ピット壁点群 SDF 構築失敗: {e}")
                elif self._pit_use_sdf and self._cfg.w_sdf > 0.0 and self._map is not None:
                    try:
                        info = self._mppi_pit.set_sdf(self._map.data, self._map.resolution,
                                                      self._map.origin[0], self._map.origin[1])
                        self.get_logger().warn(
                            f"🅿️ピット器に壁コスト有効(占有格子) w={self._cfg.w_sdf} "
                            f"距離中央{info['d_median']:.2f}m")
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().error(f"⚠️ピット SDF 構築失敗: {e}")
                self._mppi = self._mppi_pit
                self._pit_active = True
                self.get_logger().warn(
                    f"🅿️ピット出口モード ON: 参照線まで {d:.1f} m・経路 {len(pit_ref.x)} 点・速度 {self._pit_speed:.1f} m/s")
                try:
                    pm = Path(); pm.header.frame_id = "map"
                    pm.header.stamp = self.get_clock().now().to_msg()
                    for px, py in zip(pit_ref.x, pit_ref.y):
                        ps = _PitPoseStamped(); ps.header = pm.header
                        ps.pose.position.x = float(px); ps.pose.position.y = float(py)
                        ps.pose.orientation.w = 1.0
                        pm.poses.append(ps)
                    self._pit_path_pub.publish(pm)
                except Exception as e:  # noqa: BLE001
                    self.get_logger().error(f"⚠️ピット経路 publish 失敗: {e}")
            return
        if self._pit_active:
            ref = self._mppi_pit.ref
            d_end = math.hypot(state[0] - ref.x[-1], state[1] - ref.y[-1])
            # 【★ピット中の計器・2026-09-07 §82】0.5 s ごとに位置・向き・速度・最寄り wp・壁距離・舵。
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if now_s - self._pit_dbg_t >= 0.5:
                self._pit_dbg_t = now_s
                try:
                    k = int(ref.grid.query(np.array([state[0]]), np.array([state[1]]))[0])
                    dk = math.hypot(state[0] - ref.x[k], state[1] - ref.y[k])
                    dw = float(self._mppi_pit._sdf_at(np.array([state[0]]), np.array([state[1]]))[0]) \
                        if getattr(self._mppi_pit, "_sdf", None) is not None else float("nan")
                    st, ac = getattr(self, "_last_cmd", (float("nan"), float("nan")))
                    self.get_logger().info(
                        f"🅿️pit xy=({state[0]:.2f},{state[1]:.2f}) yaw={state[2]:+.2f} v={state[3]:.2f} "
                        f"wp{k}/{len(ref.x)} 線から{dk:.2f}m 壁{dw:.2f}m 終点{d_end:.1f}m "
                        f"指令 舵={st:+.3f} 加速={ac:+.2f}")
                except Exception as e:  # noqa: BLE001
                    self.get_logger().info(f"🅿️pit dbg err {e}")
            if d_end <= self._pit_done_m:
                self._mppi = self._mppi_race
                self._pit_active = False
                self.get_logger().warn(f"🅿️ピット出口モード OFF: 終点まで {d_end:.1f} m・通常の参照線へ")

    def _stopped_behind_stopped_vehicle(self) -> bool:
        """★停止保持（安全ゲート 1）: 自車が止まっていて、車体前方 escape_hold_stopped_m 以内・
        横 1.6 m 以内に速度 0.3 m/s 未満の他車が居るか。0.0 で常に False（従来と同一）。
        【★時間上限・2026-09-07 §80】保持が escape_hold_max_sec を超えたら False を返して
        脱出（バック）へ移す。test1（止まって待つ＝正解）は短時間で判定が済むが、test5/6
        （詰まって止まる＝解決しない）は上限後にバックへ。利用者原則「止まる＝バグ」。既定 0=無制限。"""
        hold_m = float(getattr(self, "_escape_hold_stopped_m", 0.0))
        if hold_m <= 0.0 or self._odom is None:
            return False
        st = self._ego_state()
        if abs(float(st[3])) > 0.3:
            self._hold_since = None
            return False
        c, s = math.cos(st[2]), math.sin(st[2])
        found = False
        for ox, oy, ovx, ovy in (self._rivals or []):
            if math.hypot(ovx, ovy) > 0.3:
                continue
            dx, dy = ox - st[0], oy - st[1]
            lon = c * dx + s * dy
            lat = -s * dx + c * dy
            # 横 2.5 m: 横一列の停止車は中心間 1.7-2.1 m で並ぶ（gate1）。止まっている自車の
            # 前方にそれだけ近い停止車が居れば「意図した停止」とみなす。
            if 0.0 < lon < hold_m and abs(lat) < 2.5:
                found = True
                break
        if not found:
            self._hold_since = None
            return False
        # 時間上限: 保持が続きすぎたら解除して脱出へ（止まり続けても解決しない）。
        max_sec = float(getattr(self, "_escape_hold_max_sec", 0.0))
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self._hold_since is None:
            self._hold_since = now_s
        if max_sec > 0.0 and (now_s - self._hold_since) > max_sec:
            return False
        return True

    def _pit_pure_pursuit_tick(self) -> None:
        """ピット中の Pure Pursuit（§82）。前方注視点 Ld 先の参照点へ δ=atan(2L sinα/Ld)。
        速度は pit_speed 一定（前方 1.6 m の壁距離 < 0.9 m なら半減）。"""
        state = self._ego_state()
        ref = self._mppi_pit.ref
        x, y, yaw, v = float(state[0]), float(state[1]), float(state[2]), float(state[3])
        rv = getattr(self, "_pit_rev", None)
        if rv is not None and not rv["done"]:
            # 【★後退区間（§83 test6）】密集（前 2 m に停止車・左は 46° 傾いた車の張り出しで幅ゼロ）からは
            #   一度まっすぐ下がってから右へ膨らむしかない。後退の Pure Pursuit: 後ろ向きを進行方向として
            #   到達点への角度 α をとり、舵は前進と符号反転（後退＋左舵で車は進行方向の右へ曲がる）。
            if rv["start"] is None:
                rv["start"] = (x, y)
                self._publish_gear(GearCommand.REVERSE)
                self.get_logger().warn(f"🅿️後退区間 開始: {rv['m']:.1f} m 下がる（到達点 {rv['target']}）")
            trav = math.hypot(x - rv["start"][0], y - rv["start"][1])
            tx, ty = rv["target"]
            d_t = math.hypot(tx - x, ty - y)
            if trav >= rv["m"] or d_t < 0.6:
                rv["done"] = True
                self._publish_gear(GearCommand.DRIVE)
                self.get_logger().warn(f"🅿️後退区間 終了: {trav:.1f} m 下がった（到達点まで {d_t:.1f} m）→ 前進経路へ")
            else:
                back_yaw = yaw + math.pi
                alpha = math.atan2(ty - y, tx - x) - back_yaw
                alpha = math.atan2(math.sin(alpha), math.cos(alpha))
                L = float(self._cfg.length)
                ld = max(1.0, d_t)
                steer = -math.atan2(2.0 * L * math.sin(alpha), ld)
                dmax = self._pit_delta_max if self._pit_delta_max > 0.0 else float(self._cfg.delta_max)
                steer = max(-dmax, min(dmax, steer))
                now_s = self.get_clock().now().nanoseconds * 1e-9
                if now_s - getattr(self, "_pp_dbg_t", 0.0) >= 0.5:
                    self._pp_dbg_t = now_s
                    self.get_logger().info(
                        f"🅿️rev xy=({x:.2f},{y:.2f}) yaw={yaw:+.2f} v={v:.2f} 後退 {trav:.1f}/{rv['m']:.1f} m "
                        f"α={math.degrees(alpha):+.0f}° 指令 舵={steer:+.3f}")
                msg = AckermannControlCommand()
                msg.stamp = self.get_clock().now().to_msg()
                msg.lateral.stamp = msg.stamp
                msg.longitudinal.stamp = msg.stamp
                self._last_cmd = (float(steer), -1.0)
                msg.lateral.steering_tire_angle = float(steer * self._gain)
                msg.longitudinal.speed = 1.0          # 大きさ（向きは REVERSE ギア）
                msg.longitudinal.acceleration = 1.0
                self._cmd_pub.publish(msg)
                return
        k = int(ref.grid.query(np.array([x]), np.array([y]))[0])
        Ld = max(float(self._pit_pp_lookahead), 0.6 * max(0.0, float(v)))   # 速いほど遠くを見る（§83）
        j = k
        while j < len(ref.x) - 1 and (ref.s[j] - ref.s[k]) < Ld:
            j += 1
        tx, ty = float(ref.x[j]), float(ref.y[j])
        # 壁点群 SDF の勾配で注視点を壁の遠い側へ寄せる（局所の最大クリアランス線に沿わせる）。
        d_ego = float("nan")
        if getattr(self._mppi_pit, "_sdf", None) is not None:
            sa = self._mppi_pit._sdf_at
            d_ego = float(sa(np.array([x]), np.array([y]))[0])
            if d_ego < 1.2:
                gx = float(sa(np.array([x + 0.2]), np.array([y]))[0] - sa(np.array([x - 0.2]), np.array([y]))[0]) / 0.4
                gy = float(sa(np.array([x]), np.array([y + 0.2]))[0] - sa(np.array([x]), np.array([y - 0.2]))[0]) / 0.4
                gn = math.hypot(gx, gy)
                if gn > 1e-6:
                    bias = min(0.4, 0.6 * (1.2 - d_ego))
                    tx += bias * gx / gn
                    ty += bias * gy / gn
        ld = max(0.5, math.hypot(tx - x, ty - y))
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        L = float(self._cfg.length)
        steer = math.atan2(2.0 * L * math.sin(alpha), ld)
        dmax = self._pit_delta_max if self._pit_delta_max > 0.0 else float(self._cfg.delta_max)
        steer = max(-dmax, min(dmax, steer))
        v_t = float(self._pit_speed)
        if getattr(self, "_pit_speed_path", 0.0) > 0.0:
            v_t = float(self._pit_speed_path)        # 誘導路ごとの速度（§83）
        d_front = float("nan")
        if getattr(self._mppi_pit, "_sdf", None) is not None:
            fx, fy = x + 1.6 * math.cos(yaw), y + 1.6 * math.sin(yaw)
            d_front = float(self._mppi_pit._sdf_at(np.array([fx]), np.array([fy]))[0])
            if d_front < 1.1 or (d_ego == d_ego and d_ego < 1.1):
                v_t = min(v_t, 0.6)
            elif self._pit_speed_open > 0.0 and d_front > 1.8 and d_ego == d_ego and d_ego > 1.8:
                v_t = float(self._pit_speed_open)     # ★開けた場所（§83）
        accel = max(float(self._cfg.a_min), min(float(self._cfg.a_max), 2.0 * (v_t - v)))   # ゲイン 1.0→2.0（§83: 合流 23 s の短縮）
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if now_s - getattr(self, "_pp_dbg_t", 0.0) >= 0.5:
            self._pp_dbg_t = now_s
            dk = math.hypot(x - ref.x[k], y - ref.y[k])
            self.get_logger().info(
                f"🅿️pp xy=({x:.2f},{y:.2f}) yaw={yaw:+.2f} v={v:.2f} wp{k}->{j}/{len(ref.x)} "
                f"線から{dk:.2f}m α={math.degrees(alpha):+.0f}° 壁{d_ego:.2f}/前{d_front:.2f}m 指令 舵={steer:+.3f} 加速={accel:+.2f}")
        msg = AckermannControlCommand()
        msg.stamp = self.get_clock().now().to_msg()
        msg.lateral.stamp = msg.stamp
        msg.longitudinal.stamp = msg.stamp
        self._last_cmd = (float(steer), float(accel))
        msg.lateral.steering_tire_angle = float(steer * self._gain)
        msg.longitudinal.acceleration = float(accel)
        msg.longitudinal.speed = float(max(0.0, v + accel * 0.1))
        self._cmd_pub.publish(msg)

    def _pit_wall_grid(self, pit_ref):
        """壁点群 (N,2) → set_sdf 用の占有格子 (1=free/0=wall)・行は画像座標（上が北）。
        範囲は壁点群とピット経路の外接矩形 + 6 m。格子外は _sdf_at が 0＝壁扱いにする。"""
        import os
        p = self._pit_walls_file
        if not os.path.isabs(p):
            from ament_index_python.packages import get_package_share_directory
            p = os.path.join(get_package_share_directory("multi_purpose_mpc_ros"), p)
        E = np.asarray(np.load(p), dtype=np.float64).reshape(-1, 2)
        res, pad = 0.1, 6.0
        rx, ry = np.asarray(pit_ref.x, dtype=np.float64), np.asarray(pit_ref.y, dtype=np.float64)
        xmin = min(E[:, 0].min(), rx.min()) - pad
        ymin = min(E[:, 1].min(), ry.min()) - pad
        xmax = max(E[:, 0].max(), rx.max()) + pad
        ymax = max(E[:, 1].max(), ry.max()) + pad
        w = int((xmax - xmin) / res) + 1
        h = int((ymax - ymin) / res) + 1
        occ = np.ones((h, w), dtype=np.uint8)
        c = ((E[:, 0] - xmin) / res + 0.5).astype(np.int64)
        r = (h - 1) - ((E[:, 1] - ymin) / res + 0.5).astype(np.int64)
        ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
        occ[r[ok], c[ok]] = 0
        return occ, res, float(xmin), float(ymin), int(ok.sum())

    def _escape_delta_max(self) -> float:
        return float(self._cfg.delta_max)

    def _ego_state(self):
        p = self._odom.pose.pose
        v = float(self._odom.twist.twist.linear.x)
        return np.array([p.position.x, p.position.y, _yaw_from_quat(p.orientation), v])

    def _update_engage(self, state, rivals, cte, head, tac_state, offset):
        """engage を更新する。

        【稼働率を絞る・2026-08-01 実測で全面的に書き直した】
        以前は「前方 trigger_dist(14m) 以内に同一レーンの車が居る」で engage していた。
        overtake-ab では前走車がほぼ常にその範囲に居るため、**MPPI が走行の約55%を
        握っていた**（実測、engaged=True が 48/88 サンプル）。MPPI は横に出す能力は
        高い（オフセット実現率 +0.37 で NMPC の +0.23 を上回る）が、ライン保持が弱く
        壁の内側にいた時間が NMPC の10倍だった（7〜11% 対 0.01〜1.23%）。
        clean な区間まで運転させれば当然そちらの弱点が出る。

        そこで **「横に出すコミットが実際に始まっている間」だけ**渡す。寄り切りに要る
        数秒だけなので稼働率は一桁%に落ち、弱点はほとんど露出しない。
        至近距離だけは例外で、NMPC は横回避の手段を持たないため無条件に渡す。
        """
        now = self.get_clock().now()
        # 【MPPI を唯一の制御器にするモード・2026-08-21】
        # セレクタで MPC と切り替えるのをやめ、**MPPI が全周を運転する**構成。
        # 渡す/返すが無いので engage の条件も打ち切りも要らない（89% がタイマー
        # 打ち切りだったのはハンドオーバ前提の設計に由来する）。
        # 復帰は触らない: control_selector は recovery_active を最優先で扱うので、
        # 楔からの脱出はこれまでどおり復帰側が持つ。
        # ⚠️ 既定 false。true にすると MPC の出力は一度も車に届かない。
        if self._always_engage:
            if not self._engaged:
                self._engaged = True
                self._engaged_since = now
                self.get_logger().warn("[mppi] 常時 engage（MPPI が唯一の制御器）")
            self._duty_commit += 1
            return          # engage の publish は _tick 側でまとめて行う

        near = float("inf")
        if rivals:
            near = min(math.hypot(rx - state[0], ry - state[1])
                       for rx, ry, _, _ in rivals)
        committing = (tac_state == "OVERTAKE"
                      and abs(offset) >= self._engage_min_offset)
        emergency = self._use_emergency_engage and near <= self._emergency_dist
        # 稼働の内訳。どちらが稼働率を食っているかが分からないと絞りようがない。
        if self._engaged:
            if committing:
                self._duty_commit += 1
            elif emergency:
                self._duty_emergency += 1
            else:
                self._duty_tail += 1     # 解除待ち（release_hold）のぶん

        if not self._engaged:
            # 連続で握り続けたあとは少し置く（timeout 直後の即再 engage を防ぐ）
            if (self._engage_cooldown_until is not None
                    and now < self._engage_cooldown_until and not emergency):
                return
            # 走れているときだけ渡す。止まっている/横を向いている状態で渡すと
            # 復帰動作と喧嘩して深いスピンになる（1位チームも同じ失敗を記録している）。
            healthy = state[3] > self._min_engage_speed and abs(head) < self._max_head_err
            if emergency or (committing and healthy):
                self._engaged = True
                self._engaged_since = now
                self._release_since = None
            return

        # 【必ず有限時間で返す】以前の解除条件は |cte|<0.5 かつ |head|<0.25 を要求して
        # いたため、MPPI がラインを外すと条件が永久に成立せず握りっぱなしになった。
        # コミットが終わったら返す。加えて、どんな場合でも上限時間で打ち切る。
        held = (now - self._engaged_since).nanoseconds / 1e9 if self._engaged_since else 0.0
        if held >= self._max_engage_sec:
            self._engaged = False
            self._release_since = None
            self._engage_cooldown_until = now + rclpy.duration.Duration(
                seconds=self._engage_cooldown)
            self.get_logger().warn(
                f"[mppi] engage を上限{self._max_engage_sec:.0f}秒で打ち切り "
                f"(cte={cte:+.2f} head={head:+.2f})")
            return
        if committing or emergency:
            self._release_since = None
            return
        if self._release_since is None:
            self._release_since = now
        elif (now - self._release_since).nanoseconds / 1e9 >= self._release_hold:
            self._engaged = False
            self._release_since = None

    # ------------------------------------------------------------------
    def _tick(self):
        if self._odom is None or self._mppi is None:
            return
        self._scene_reset_check(self._ego_state())
        # ★ピット出口モード（既定 OFF）: 発進時に 1 回判定し、出入りで解く器を入れ替える
        self._update_pit_mode(self._ego_state())
        if self._pit_active and getattr(self, "_pit_follow", 0) == 1:
            self._pit_pure_pursuit_tick()
            return
        # 【bt_navigator へ空き情報を配る・2026-08-22 追加】
        # ⚠️ **これが抜けていた**。`/localization/free_space` は bt_navigator が
        #    脱出の相（前進できるか）と後退の打ち切りに使う信号で、MPC 構成では
        #    mpc_controller が配っている。MPPI 構成では誰も配らないので、
        #    bt_navigator は「前方の空き 0.00m」＝**完全に塞がっている**と誤認し、
        #    前進相が成立せず後退を繰り返した（清走で脱出158回・1周164秒）。
        # ⚠️ 移設の検証を **MPC 構成でしか行わなかった**のが原因。
        #    「片方の構成で通っても、もう片方の健全性は保証しない」は今夜2度目。
        # 脱出の判定より前に配る（MPC 側と同じ順序）。
        pose = self._escape_pose()
        self._publish_free_space(pose)

        # 【★停止保持・2026-08-30 安全ゲート 1】停止車の直後で止まっているあいだは
        # 脱出要求を受け付けない（core/escape_executor.py の入口で見る）。0.0 で無効。
        hold = self._stopped_behind_stopped_vehicle()
        if hold != getattr(self, "_escape_hold", False):
            self._escape_hold = hold
            self.get_logger().warn("🛑停止保持: 停止車の直後で停止中＝脱出要求を抑止"
                                   if hold else "🛑停止保持 解除")

        # 【脱出が最優先・2026-08-21】判断は bt_navigator が持ち、ここは実行係。
        # 握っている周期は MPPI を回さない（MPC 側と同じ順序・同じ扱い）。
        if self._update_reverse_escape(self.get_clock().now(), pose):
            return
        self._republish_gear_relay()
        state = self._ego_state()
        rivals = self._rivals
        # 【★静的障害物の注入・2026-09-07 §75】既定空＝挙動不変。安全ゲートのシーンには
        # V2X に載らない常設カート（駐機列 (89629-89633, 43128-43136)）があり、LiDAR off の
        # ゲート構成では原理的に見えない。位置は Unity シーンから既知なので env で渡す。
        if self._static_obs:
            rivals = list(rivals) + self._static_obs

        ref = self._mppi.ref
        wp = int(ref.grid.query(np.array([state[0]]), np.array([state[1]]))[0])
        dx, dy = state[0] - ref.x[wp], state[1] - ref.y[wp]
        cte = math.cos(ref.psi[wp]) * dy - math.sin(ref.psi[wp]) * dx
        head = (state[2] - ref.psi[wp] + math.pi) % (2 * math.pi) - math.pi

        if not getattr(self, "_diag_done", False):
            self._diag_done = True
            q = self._odom.pose.pose.orientation
            self.get_logger().warn(
                f"[診断] 自車 yaw={state[2]:+.3f} (quat x={q.x:+.3f} y={q.y:+.3f} "
                f"z={q.z:+.3f} w={q.w:+.3f})  wp={wp} ref.psi={ref.psi[wp]:+.3f} "
                f"head={head:+.3f}  自車xy=({state[0]:.1f},{state[1]:.1f}) "
                f"wp_xy=({ref.x[wp]:.1f},{ref.y[wp]:.1f}) "
                f"次wp_xy=({ref.x[(wp+1) % len(ref.x)]:.1f},{ref.y[(wp+1) % len(ref.x)]:.1f})")

        # 【順序に意味がある】engage の判定は戦術層の結果（いま横に出すコミットを
        # しているか）を見るので、必ず戦術層を先に回す。
        # 戦術層は単独走行では cap=inf / offset=0 を返すのでソロ挙動は変わらない。
        now_s = self.get_clock().now().nanoseconds / 1e9
        dt = 1.0 / max(self._rate, 1.0) if self._last_tick_t is None \
            else min(0.5, max(1e-3, now_s - self._last_tick_t))
        self._last_tick_t = now_s
        # 「抜いて稼げる速度差」を測るための、その地点のコーナー限界速度
        v_corner = float(self._mppi.v_target_ref[wp])
        if self._use_bt_tactics:
            offset = self._bt_offset
            cap = self._bt_speed_cap
            tac_state = "OVERTAKE" if self._bt_overtake else "CRUISE"
            self._tac_diag = (f"BT offset={offset:+.2f} cap={cap:.2f} "
                              f"{'追越' if self._bt_overtake else '巡航'}")
        else:
            cap, offset, self._tac_diag = self._tactics.update(
                ref, state, cte, head, rivals, dt, v_corner)
            tac_state = self._tactics.state

        self._update_engage(state, rivals, cte, head, tac_state, offset)
        # 【後退中に降りる機構は削除・2026-08-22】
        # 以前は `/control/mpc/reverse_request` を購読して engage を落としていたが、
        # ⚠️ **このトピックには publisher が存在しない**（control_selector.py:216 の注記）
        # ＝ 一度も働いていない死んだ配線だった。しかも属性名 `_reverse_active` が
        # 脱出 Mixin の**状態変数と衝突**し、`'bool' object is not callable` で
        # MPPI ノードが落ちていた（第1関門1回目・0周の原因）。
        # 現在は脱出が出力を握っている周期は `_tick` の先頭で return するので不要。
        self._engage_pub.publish(Bool(data=self._engaged))
        self._engaged_ticks += 1 if self._engaged else 0
        self._total_ticks += 1
        _now = time.perf_counter()
        if getattr(self, '_rate_prev_t', None) is not None:
            self._tick_dt.append(_now - self._rate_prev_t)
        self._rate_prev_t = _now

        # 遅れの初期値は「いま実現しているタイヤ角」。ヨーレートから逆算する
        # （舵角の実測トピックが無いため）。低速では v が分母で暴れるので使わない。
        v_now = float(state[3])
        steer0 = None
        if v_now > 1.0:
            wz = float(self._odom.twist.twist.angular.z)
            steer0 = math.atan(wz * self._cfg.length / v_now)

        t0 = time.perf_counter()
        # ★T13: 戦術層の「近距離で速く接近中」をその周期だけ解く器へ渡す（門が閉じていれば False）
        self._mppi.hard_cap_force = bool(getattr(self._tactics, "closing_active", False)) if not self._use_bt_tactics else False
        if self._stopped_sdf_margin > 0.0 and not self._use_bt_tactics and not self._pit_active:
            _slow = getattr(self._tactics, "_span_stop", None) is not None
            _want = self._stopped_sdf_margin if _slow else float(self._cfg.sdf_margin)
            if abs(float(self._mppi.cfg.sdf_margin) - _want) > 1e-9:
                # ⚠️ dataclasses.replace で**別オブジェクトに差し替えてはいけない**（2026-09-09）。
                # MPPI は cfg を参照で持っており、走行中の重み差し替え（w_cte 等）と
                # K 自動調整は self._cfg を直接書き換える前提。差し替えると共有が切れ、
                # 以後それらが解く器へ一切届かなくなる（_adapt_k_tick の註釈と矛盾する）。
                self._mppi.set_sdf_margin(_want)
                self._sdf_overlay_n = getattr(self, "_sdf_overlay_n", 0) + 1
        # 【★ピットモードは戦術層を通さない・2026-09-07 §75】ピット（場外）は占有格子で
        # 「壁の中」なので、race_tactics の幅ゲートが cap=0 の栓をかけて 1mm も動けなくなる
        # （gates6 test3: 130 秒で 4.2 m・SDF幅 1426 回）。ピット経路は §29 の設計どおり
        # 埋め込み経路の追従だけで走る。_pit_active はレースでは発火しない（0/332 台・§73）。
        if self._pit_active:
            offset, cap, lane_arg = 0.0, self._pit_speed, None
        else:
            lane_arg = None if self._use_bt_tactics else self._tactics.lane
            # ★忍び足（既定 OFF）・2026-09-07 §80 改: 利用者「止まらず速度を落として探索しながら
            # 通ればいい・完全停止は不要」。crawl_after 秒の待ちを撤廃し、**cap が crawl_speed
            # 未満なら常に crawl_speed へ底上げ**（＝止まる前から微速下限を保証）。進退の判断は
            # MPPI の障害物コストに委ねる（本当に塞がっていればロールアウトが高コストで進まない）。
            # crawl_after は「即時(<=0)なら常時／>0 なら停止 crawl_after 秒後」の切替に転用。
            # 【★既定は crawl_speed 0.0＝OFF・2026-09-07 21:40 修正】4cbac36 は speed 既定 0.8 のまま
            # after<=0 を「常時」にしたため、レース既定で 0.8 m/s の下限が常にかかっていた（既定 OFF
            # の主張が偽）。ON にするには MPPI_CRAWL_SPEED>0 を明示する。
            if self._crawl_speed > 0.0:
                apply = True
                if self._crawl_after > 0.0:
                    # 従来互換: 停止が crawl_after 秒続いてから
                    if float(state[3]) < 0.15:
                        if self._stopped_since is None:
                            self._stopped_since = now_s
                        apply = (now_s - self._stopped_since) > self._crawl_after
                    else:
                        self._stopped_since = None
                        apply = False
                if apply and cap < self._crawl_speed:
                    cap = self._crawl_speed
        # ★楔の型の判定に使う（2026-09-09）。戦術層が「自分で止めている」かを脱出側へ伝える
        #   唯一の経路。cap は前に車が居なければ inf なので、有限で小さい＝意図した停止。
        self._last_speed_cap = float(cap)
        steer, accel, pred = self._mppi.solve(
            state, rivals if rivals else None,
            lateral_offset=offset, speed_cap=cap, steer0=steer0,
            lane=lane_arg)
        self._solve_ms.append(1e3 * (time.perf_counter() - t0))
        self._adapt_k_tick(self._solve_ms[-1])
        self._check_prediction(state, pred)
        if getattr(self._tactics, "gate_strict_only_log", ""):
            self.get_logger().warn(self._tactics.gate_strict_only_log, throttle_duration_sec=1.0)
            self._tactics.gate_strict_only_log = ""
        if getattr(self._tactics, "gate_block_log", ""):
            # per-tick だと多すぎるので 1秒に1行へ間引く（帯の帰属には十分）
            self.get_logger().warn(self._tactics.gate_block_log, throttle_duration_sec=1.0)
            self._tactics.gate_block_log = ""
        # 🛑継続落ち（per-tick・落ちた s を帯に帰属させる）
        # ⚠️ 2026-08-26 の初回検証で**この配線を忘れており 🛑行が0本**だった。
        #    `継続落ち 6回/0.2秒` の回数は solve 行から読めたが、**どの s で落ちたかが
        #    読めず**、合格線「5.8% の帯に集中するか」を判定できなかった。
        #    [[positive_control_not_firing_count]]: 計数だけでは機構は測れない。
        if getattr(self._tactics, "gate_hold_log", ""):
            self.get_logger().warn(self._tactics.gate_hold_log)
            self._tactics.gate_hold_log = ""
        if getattr(self._tactics, "commit_log", ""):
            # 🎯着手は throttle しない（遷移は1回きりで、落とすと主指標が数えられない）
            self.get_logger().warn(self._tactics.commit_log)
            self._tactics.commit_log = ""
        d = getattr(self._mppi, "last_diag", None)
        if d and self._engaged:
            self._wall_diag.append((d["room_min"], d["tight"], d["bound_over"]))
        if len(self._wall_diag) >= 600:
            a = np.array(self._wall_diag); self._wall_diag = []
            self.get_logger().info(
                f"[mppi] 壁項(engage中 n={len(a)}) 計画の余裕min 中央"
                f"{np.median(a[:, 0]):+.2f}m p10 {np.percentile(a[:, 0], 10):+.2f}m "
                f"| 余裕0.5m未満を含むtick {100 * np.mean(a[:, 1] > 0):.0f}% "
                f"| 許容を割り込む計画 {100 * np.mean(a[:, 2] > 0):.0f}%")
        if len(self._tick_dt) >= 200:
            _d = np.array(self._tick_dt); self._tick_dt = []
            # ⚠️ MPC と**同一の文言**にすること。ゲートの解析器が
            #    `grep -oE 'Ave: [0-9.]+ Hz'` で両側を拾えるようにするため。
            self.get_logger().info(
                f'[mppi] Ave: {1.0/max(np.mean(_d),1e-6):.2f} Hz '
                f'(中央 {1.0/max(np.median(_d),1e-6):.2f} / 最悪 {1.0/max(np.max(_d),1e-6):.2f} Hz)')
        if len(self._solve_ms) >= 200:
            a = np.array(self._solve_ms); self._solve_ms = []
            self.get_logger().info(
                f"[mppi] solve 中央値{np.median(a):.2f}ms p95 {np.percentile(a,95):.2f}ms "
                f"K={self._cfg.num_samples} "
                f"engaged={self._engaged} 稼働率"
                f"{100.0 * self._engaged_ticks / max(1, self._total_ticks):.1f}%"
                f"[追越{100.0 * self._duty_commit / max(1, self._total_ticks):.1f}"
                f"/緊急{100.0 * self._duty_emergency / max(1, self._total_ticks):.1f}"
                f"/余韻{100.0 * self._duty_tail / max(1, self._total_ticks):.1f}] "
                f"cte={cte:+.2f} head={head:+.2f} "
                f"他車{len(rivals)}台 | {self._tac_diag}"
                # 【累積で出す・2026-08-23】診断文字列は200tickに1回の**瞬間値**なので
                # `並走保持` の grep 件数では被覆率を測れない。tick 積算をそのまま出す。
                + (f" | 並走保持 {self._tactics.overlap_hold_n}回/"
                   f"{self._tactics.overlap_hold_sec:.1f}秒"
                   f"(有効{self._tactics.overlap_hold_eff_sec:.1f}秒)"
                   + (f" | 並走回避 {self._tactics.active_sec:.1f}秒"
                      f"(余裕内{self._tactics.active_room_sec:.1f}秒"
                      f"/側反転{self._tactics.active_flips}回)"
                      if self._tactics.cfg.overlap_active_m > 0.0 else "")
                   + (f" | 発進交通 自車側{self._tactics.abeam_side_sec:.1f}秒"
                      f"/譲り{self._tactics.abeam_yield_sec:.1f}秒"
                      if (self._tactics.cfg.abeam_ego_side
                          or self._tactics.cfg.abeam_guard_lat > 0.0) else "")
                + (f" | 側選択 {self._tactics.lane_pick_sec:.1f}秒"
                   f" | 幅不足 通れた{self._tactics.narrow_passable_sec:.1f}秒"
                   f"/通れず{self._tactics.narrow_blocked_sec:.1f}秒"
                   + (f" | 幅判定差 {self._tactics.clear_diff_sec:.1f}秒"
                      if self._tactics.cfg.clearance_shadow_m > 0.0 else "")
                   + (f" | 着手判定差 {self._tactics.pass_clear_diff_sec:.1f}秒"
                      if self._tactics.cfg.pass_clear_shadow_m > 0.0 else "")
                   + (f" | 縦保護TTC {self._tactics.ttc_diff_sec:.1f}秒"
                      f"(発進窓{self._tactics.ttc_start_sec:.1f}秒)"
                      if self._tactics.cfg.pass_ttc_shadow_sec > 0.0 else "")
                   + (f" | 側入替 {self._tactics.gate_flip_n}回"
                      f"/停止時解除 {self._tactics.gate_stopped_bypass_sec:.1f}秒"
                      f"/側保持 {self._tactics.gate_latch_sec_total:.1f}秒"
                      if self._tactics.cfg.pass_gate_need > 0.0 else "")
                   + (f" | 継続落ち {self._tactics.gate_hold_n}回"
                      f"/再着手禁止 {self._tactics.gate_hold_block_sec:.1f}秒"
                      if self._tactics.cfg.pass_gate_hold else "")
                   + (f" | 継続落ち(影) {self._tactics.gate_hold_shadow_n}回"
                      if self._tactics.cfg.pass_gate_hold_shadow else "")
                   + (f" | 広い側 {self._tactics.clr_wide_sec:.1f}秒"
                      f"/狭い側で見送り {self._tactics.clr_narrow_block_sec:.1f}秒"
                      if self._tactics.cfg.pass_clearance_wide > 0.0 else "")
                   + (f" | 速度差不足 {self._tactics.commit_rel_block_sec:.1f}秒"
                      if self._tactics.cfg.commit_rel_min_mps > 0.0 else "")
                   + (f" | 🔓冷却解除 {self._tactics.hold_release_n}回"
                      if self._tactics.cfg.hold_release_m > 0.0 else "")
                   + (f" | ❄️冷却免除 {self._tactics.hold_exempt_n}回"
                      if self._tactics.cfg.hold_block_slow_exempt > 0.0 else "")
                   + (f" | 🧱中断 {self._tactics.wall_abort_n}回"
                      if self._tactics.cfg.wall_abort_m > 0.0 else "")
                   + (f" | 🚧停止車列 {getattr(self._tactics, 'stopped_row_block_sec', 0.0):.1f}秒"
                      if self._tactics.cfg.stopped_row_m > 0.0 else "")
                   + (f" | 🧱SDF幅 {getattr(self._tactics, 'sdf_room_cut_n', 0)}回"
                      f"/最大-{getattr(self._tactics, 'sdf_room_cut_m', 0.0):.2f}m"
                      if self._tactics.cfg.sdf_room_m > 0.0 else "")
                   + (f" | 帯畳み {self._tactics.gate_hold_band_n}回"
                      if self._tactics._hold_ban_bands else "")
                   + (f" | 禁止帯 {self._tactics.commit_ban_sec:.1f}秒"
                      f"/遅い相手で解除 {self._tactics.commit_ban_skip_sec:.1f}秒"
                      if self._tactics._ban_bands else "")
                   + (f" | 停止車間 {self._tactics.stopped_gap_sec:.1f}秒"
                      if self._tactics.cfg.stopped_min_gap_m > 0.0 else "")
                   + (f" | 縦保護 {self._tactics.ttc_hold_sec:.1f}秒"
                      if self._tactics.cfg.pass_ttc_sec > 0.0 else "")
                   + ((f" | 先読み長 平均{self._tactics.pass_len_sum/max(self._tactics.pass_len_sec,1e-6):.1f}m"
                       f" 緩む{self._tactics.pass_len_relax_sec:.1f}秒"
                       f"/締まる{self._tactics.pass_len_tighten_sec:.1f}秒")
                      if self._tactics.cfg.pass_len_shadow else "")
                   + (f" | 🔎近接 発火{getattr(self._mppi, 'close_n', 0)}tick"
                      f" 刻み差替{getattr(self._mppi, 'close_dt_n', 0)}"
                      f" 縮退域{getattr(self._mppi, 'close_deep_n', 0)}")
                   + (f" | 🅿️停止車モジュール 上書き{getattr(self._tactics, 'stopped_overlay_sec', 0.0):.1f}秒"
                      f" 部屋いっぱい{getattr(self._tactics, 'stopped_room_fill_n', 0)}回"
                      f" lead切替{getattr(self._tactics, 'lead_switch_n', 0)}回"
                      f" cap{getattr(self._tactics, 'stopped_pass_cap_sec', 0.0):.1f}秒"
                      f" 真横保持{getattr(self._tactics, 'abeam_hold_stopped_sec', 0.0):.1f}秒"
                      f" 制動則{getattr(self._tactics, 'stop_brake_sec', 0.0):.1f}秒")
                   + ((f" | 統合ゲート 拒否{self._tactics.gate_block_sec:.1f}秒"
                       f"(発進窓{self._tactics.gate_block_start_sec:.1f}秒)"
                       f"/開放{self._tactics.gate_open_sec:.1f}秒 {self._tactics._gate_log}")
                      if self._tactics.cfg.gate_shadow_need > 0.0 else "")
                   if self._tactics.cfg.lane_pick_m > 0.0 else "")
                + (f" | 床外し {self._tactics.floor_skip_sec:.1f}秒"
                   f"(幅も不足{self._tactics.floor_skip_narrow_sec:.1f}秒)"
                   if self._tactics.cfg.stalled_lead_floor_skip > 0.0 else "")
                + (f" | 境界化 {self._tactics.bound_sec:.1f}秒"
                   f"(楕円解除{self._tactics.bound_skip_sec:.1f}秒"
                   f"/着手通し{self._tactics.bound_gate_sec:.1f}秒)"
                   if self._tactics.cfg.rival_bound_m > 0.0 else "")
                   + (f" | 能動影 並走{self._tactics.probe_sec:.1f}秒/"
                      f"**有効{self._tactics.probe_eff_sec:.1f}秒**/"
                      f"余裕内{self._tactics.probe_room_sec:.1f}秒/"
                      f"平均シフト要求"
                      f"{self._tactics.probe_shift / max(self._tactics.probe_eff_sec, 1e-6):.2f}m"
                      f"/lead有り並走{self._tactics.probe_lead_sec:.1f}秒"
                      if self._tactics.cfg.overlap_probe else "")
                   if not self._use_bt_tactics else ""))
        # 走行中に重みを差し替えられるようにする（再ビルド無しで A/B するため）
        for name in ("w_cte", "w_head", "w_speed", "w_prog", "w_obs", "sigma_steer"):
            v = self.get_parameter(name).value
            if getattr(self._cfg, name) != v:
                setattr(self._cfg, name, v)
                self.get_logger().warn(f"[mppi] {name} -> {v}")

        # 【★出力側の舵レート制限・2026-08-29】既定 0.0 で無効（挙動不変）。
        # 【なぜ計画側の平滑では足りないか】`sigma_steer` / `smooth_window` /
        # `steer_knots` / `lp_cutoff_hz` / `steer_rate_max` は**すべてロールアウトの
        # 計画**に効く。ジッタの本体は「**毎tick 解き直した解が跳ぶ**」ことなので、
        # 1tick の中を滑らかにしても出力は滑らかにならない。実測（ピア・1位チームと対比）:
        #   連続する指令の |Δ舵|  彼ら p50 0.010 / p95 0.039（45ms）
        #                         我々 p50 0.026 / p95 0.090（28ms）＝毎秒 4 倍のジッタ
        #   `lp_cutoff_hz=2.0` は反転 -20% にしか効かず（陽性対照 不合格）
        #   K=512 でも反転 18回/周 ＝ サンプル数でもない
        # ⚠️ 上限を掛けるのは**ワイヤへ出す直前**。gain を掛ける前の内部δで制限する。
        if self._out_steer_rate > 0.0:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if self._out_steer_prev is not None and self._out_steer_t is not None:
                dt_out = max(1e-3, min(0.5, now_s - self._out_steer_t))
                lim = self._out_steer_rate * dt_out
                steer = float(np.clip(steer, self._out_steer_prev - lim,
                                      self._out_steer_prev + lim))
            self._out_steer_prev = steer
            self._out_steer_t = now_s

        # ★G: 壁押し付けカット（既定 OFF・実機用 F1 だけ ON にする）
        accel = self._wall_cut_update(float(accel), float(state[3]), now_s)

        msg = AckermannControlCommand()
        msg.stamp = self.get_clock().now().to_msg()
        msg.lateral.stamp = msg.stamp
        msg.longitudinal.stamp = msg.stamp
        # 【割る→掛ける・2026-08-20 実ログで修正／MPPIが一度も正しく測られなかった原因】
        # 規約は「ワイヤ上の steering_tire_angle = 望むタイヤ角 × gain」で、
        # simple_pure_pursuit.cpp:310 も mpc_controller.py:1148 も **掛けて** いる
        # （後段の actuation_cmd_converter がそれを前提にしている）。ここだけ割っており、
        # 実測の実現率 0.515 と合わせると 0.515/1.639 = **内部δの 0.314倍**しか
        # 車に出ていなかった。単体試験(mppi_isolated)は core の steer をそのまま
        # プラントへ入れる＝ゲイン往復が無いので、この欠陥は出ない。
        # ⚠️ これまでの実車 MPPI の判定（稼働19.8%・交通で退行）は全部この汚染下にある。
        self._last_cmd = (float(steer), float(accel))
        # 【★本線モードの計器・2026-09-07 §82】0.5 s ごとに位置/向き/速度/指令。ゲートの test4 解析用。
        try:
            _now = self.get_clock().now().nanoseconds * 1e-9
            if _now - getattr(self, "_race_dbg_t", 0.0) >= 0.5:
                self._race_dbg_t = _now
                self.get_logger().info(
                    f"🏁ego xy=({float(state[0]):.2f},{float(state[1]):.2f}) yaw={float(state[2]):+.2f} "
                    f"v={float(state[3]):.2f} 指令 舵={float(steer):+.3f} 加速={float(accel):+.2f} | {self._tac_diag}")
        except Exception:  # noqa: BLE001
            pass
        msg.lateral.steering_tire_angle = float(steer * self._gain)
        msg.longitudinal.acceleration = float(accel)
        msg.longitudinal.speed = float(max(0.0, state[3] + accel * 0.1))
        self._cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MppiControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
