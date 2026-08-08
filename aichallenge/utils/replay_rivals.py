#!/usr/bin/env python3
"""本番ログの他車を「時刻どおりに」再生して、実レースの詰まりを1台構成で再現する。

なぜ既存のゴーストでは駄目だったか
--------------------------------
extract_ghost.py はログを *弧長の経路 + 速度プロファイル* に変換し、相手役の実車に
Pure Pursuit で追わせる方式だった。この変換は同じ場所の連続サンプルを1点に畳むので、
**「その場に止まり続けた」という事実が消える**。ところが実測（autoware(29).log）で
負けた原因はまさにそれで、s=74m で d2 が止まったまま動かず、こちらが142秒その場に
留まって1周しか走れなかった。相手が止まる場面を作れない harness では、この敗因を
再現できない。

blockade_ctl.py は相手を人工的に止めるが、止める場所も時刻もこちらが決めた値であって
本番で起きたことではない。しかも試行ごとに止まる位置が変わり、同じ設定でも結果が
別物になる。

ここでは /v2x/vehicle_positions を **記録された時刻どおりに** 流し直す。
ローカルの1台構成ではこのトピックの発行者が居ない（eval のバッグで実測0件）ので、
このノードがそのまま流せる。launch もパラメータも変更しなくてよい。

何が再現できて、何が再現できないか
--------------------------------
再現できる: 封鎖判定・追い越し地点の計画・スタック検知/脱出・車間追従・ブースト許可。
  これらは全部 V2X の位置だけを入力にしているので、本番と同じ入力が入る。
再現できない: 物理的な接触。ゴーストは AWSIM 上に実体を持たないので、こちらが
  突っ込んでも止められない。**「止まる判断をしたか」は測れるが「ぶつかったか」は
  測れない**。速度が落ちない結果が出たときは、他車をすり抜けていないかを軌跡で
  確かめること。

使い方:
    # 1) ホストで mcap から他車の位置を抜き出す（rclpy 不要）
    python3 replay_rivals.py '~/ダウンロード/rosbag2_autoware(29).mcap' \
        --export output/race29_rivals.npz
    # 2) autoware-command コンテナの中で再生する（mcap_ros2 が無いので npz を使う）
    python3 /output/replay_rivals.py /output/race29_rivals.npz
"""
import argparse
import os
import time

import numpy as np


def load_log(path, ego_id):
    """mcap から (t, {id: (x,y,z)}) の列と、記録側の自車が動き出した時刻を返す。"""
    from mcap_ros2.reader import read_ros2_messages
    frames = []
    ego_move_t = None
    for m in read_ros2_messages(
            path, topics=["/v2x/vehicle_positions", "/localization/kinematic_state"]):
        t = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            if ego_move_t is None and abs(m.ros_msg.twist.twist.linear.x) > 0.5:
                ego_move_t = t
            continue
        others = {}
        for v in m.ros_msg.vehicles:
            if v.vehicle_id == ego_id:
                continue
            others[v.vehicle_id] = (float(v.position.x), float(v.position.y),
                                    float(v.position.z))
        if others:
            frames.append((t, others))
    if not frames:
        raise SystemExit("他車の記録が見つからない（/v2x/vehicle_positions が空）")
    if ego_move_t is None:
        ego_move_t = frames[0][0]
    return frames, ego_move_t


def export_npz(bag, ego_id, out):
    """ホスト側で mcap から .npz を作る。記録側の号砲を 0 秒に合わせて保存する。"""
    frames, rec_start = load_log(bag, ego_id)
    ids = sorted({k for _, o in frames for k in o})
    rel = np.array([t - rec_start for t, _ in frames])
    xy = np.full((len(frames), len(ids), 2), np.nan)
    for i, (_, o) in enumerate(frames):
        for k, vid in enumerate(ids):
            if vid in o:
                xy[i, k] = o[vid][:2]
    np.savez_compressed(out, ids=np.array(ids), rel=rel, xy=xy)
    print("書き出した %s: 他車 %s / %d フレーム / %.0f 秒"
          % (out, ",".join(ids), len(frames), rel[-1] - rel[0]))


def load_npz(path):
    """事前に抽出した .npz を読む（コンテナ側には mcap_ros2 が無い）。"""
    z = np.load(path, allow_pickle=True)
    ids = [str(s) for s in z["ids"]]
    rel = z["rel"]
    xy = z["xy"]
    frames = []
    for i in range(len(rel)):
        others = {}
        for k, vid in enumerate(ids):
            x, y = xy[i, k]
            if np.isfinite(x):
                others[vid] = (float(x), float(y), 0.0)
        frames.append((float(rel[i]), others))
    return frames


def make_replay_class():
    """ROS の import 後にクラスを組み立てる（--export はホストで rclpy 無しに動かす）。"""
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from v2x_msgs.msg import V2XVehiclePosition, V2XVehiclePositionArray

    class Replay(Node):
        def __init__(self, args):
            super().__init__("replay_rivals")
            self.args = args
            self.frames = load_npz(args.bag)
            self.rel = np.array([f[0] for f in self.frames])
            self.duration = float(self.rel[-1] - self.rel[0])
            ids = sorted({k for _, o in self.frames for k in o})
            self.get_logger().info(
                "再生対象 %s / %d フレーム / 記録長 %.0f 秒（号砲を0秒に合わせてある）"
                % (",".join(ids), len(self.frames), self.duration))

            self.pub = self.create_publisher(
                V2XVehiclePositionArray, "/v2x/vehicle_positions", 1)
            self.t0 = None      # こちらの号砲（wall clock）
            self.create_subscription(
                Odometry, "/localization/kinematic_state", self._on_odom, 1)
            self.create_timer(0.05, self._tick)
            self.last_log = -1e9
            self._Pos = V2XVehiclePosition
            self._Arr = V2XVehiclePositionArray

        def _on_odom(self, msg):
            if self.t0 is None and abs(msg.twist.twist.linear.x) > self.args.start_speed:
                self.t0 = time.time()
                self.get_logger().info("🏁 自車の発進を検知。他車の再生を開始する")

        def _tick(self):
            if self.t0 is None:
                return
            el = time.time() - self.t0
            if el > self.duration:
                if not self.args.loop:
                    return
                el = el % self.duration
            i = min(int(np.searchsorted(self.rel, self.rel[0] + self.args.start_at + el)),
                    len(self.frames) - 1)
            _, others = self.frames[i]

            msg = self._Arr()
            now = self.get_clock().now().to_msg()
            msg.header.stamp = now
            msg.header.frame_id = "map"
            for vid, (x, y, z) in others.items():
                v = self._Pos()
                v.header.stamp = now
                v.header.frame_id = "map"
                v.vehicle_id = vid
                v.position.x, v.position.y, v.position.z = x, y, z
                # 記録に共分散は入っていない。0 だと下流が「不確実性ゼロ」と
                # 解釈しうるので、小さいが有限の値を置く。
                v.covariance.x = v.covariance.y = 0.1
                v.covariance.z = 0.0
                msg.vehicles.append(v)
            self.pub.publish(msg)

            if el - self.last_log > 10.0:
                self.last_log = el
                self.get_logger().info(
                    "  再生 %.0f/%.0f 秒: %s"
                    % (el, self.duration,
                       " ".join("%s(%.0f,%.0f)" % (k, p[0], p[1])
                                for k, p in others.items())))

    return Replay


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", help="再生する .npz（--export のときは元の .mcap）")
    ap.add_argument("--ego-id", default="d1", help="記録側の自車ID（再生から除く）")
    # 【記録のどこから流すか・2026-08-08 追加】号砲を記録の 0秒に合わせると、相手が
    # 詰まりを作っている時間帯と自車がそこを通る時刻が噛み合わないことがある。
    # 実測(race49): d2 が T8 に駐まるのは記録の t=273〜470秒。既定の 0秒開始で流すと
    # 自車は6周とも素通りしてしまい、本番の 211秒の停止を再現できなかった。
    # 駐まっている区間の頭から流せば、1周目で確実にその状況に入る。
    ap.add_argument("--start-at", type=float, default=0.0,
                    help="記録のこの時刻[秒]から再生を始める（詰まりの区間へ直接入れる）")
    ap.add_argument("--start-speed", type=float, default=0.5,
                    help="自車がこの速度[m/s]を超えたら再生開始（号砲合わせ）")
    ap.add_argument("--loop", action="store_true",
                    help="記録の終端まで行ったら先頭へ戻る")
    ap.add_argument("--export", help="mcap から .npz を書き出して終了（ホストで実行）")
    args = ap.parse_args()
    args.bag = os.path.expanduser(args.bag)
    if args.export:
        export_npz(args.bag, args.ego_id, args.export)
        return

    import rclpy
    Replay = make_replay_class()
    rclpy.init()
    node = Replay(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
