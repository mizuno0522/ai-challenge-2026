#!/usr/bin/env python3
"""記録した他チームの軌跡を V2X に流し込む（②の土俵・2026-09-10 §102.37）。

【なぜこの形か】
- `--replay0` は**この AWSIM に存在しない**（§102.19 でバイナリを走査して確認）。
- 既存のゴースト機構は**相手役が実車＝追従器が要る**ので速い線を追えない
  （09-08 に上限を開けたら相手役が 1-3 周・罰 33-45 件で壁に当たり続けた）。
- 我々は他車を **`/v2x/vehicle_positions` だけ**で見ている（AWSIM の NPC は V2X に載らず、
  bt_navigator は 34 分走って検知 0 件）。＝ **そこへ流せば追従器は要らない。**

【使い方】AWSIM を **`--v2x off`** で起動して、このノードが単独で publish する。
そうしないと AWSIM の（1 台構成では空の）配列と交互に届いてゴーストが点滅する。

    ros2 run 相当:  python3 /aichallenge/utils/v2x_ghost.py --track /aichallenge/utils/ghost_tracks/run107.npz

【時刻合わせ】`/awsim/status` の lap_time（添字 2）が > 0 になった時刻を race t=0 とみなし、
記録の相対時刻に合わせて内挿する。⚠️ ノード起動時刻を原点にすると、立ち上がりの揺れで
数秒ずれ、発進の混み合いが再現できない。

⚠️ **この相手は物理を持たない**。すり抜けるので**接触の罰は出ない**。
   測れるのは「交通で失う時間」「抜けるか」まで。接触の土俵にはならない。
"""
import argparse
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from v2x_msgs.msg import V2XVehiclePosition, V2XVehiclePositionArray


class V2XGhost(Node):
    def __init__(self, track, rate, ids):
        super().__init__("v2x_ghost")
        z = np.load(track)
        self.tracks = {k: z[k] for k in z.files if (not ids or k in ids)}
        if not self.tracks:
            raise RuntimeError(f"{track} に車両が無い（{z.files}）")
        self.get_logger().warn(
            f"👻V2X ゴースト: {list(self.tracks)} / "
            f"{max(v[-1,0] for v in self.tracks.values()):.0f} 秒ぶん")
        self.pub = self.create_publisher(V2XVehiclePositionArray, "/v2x/vehicle_positions", 1)
        self.t0 = None      # race t=0 に対応する wall 時刻
        self.n = 0
        self.create_subscription(Float32MultiArray, "/awsim/status", self._status, 1)
        self.create_timer(1.0 / rate, self._tick)

    def _status(self, msg):
        if self.t0 is not None or len(msg.data) <= 2:
            return
        lap_t = float(msg.data[2])
        if lap_t > 0.0:
            self.t0 = self.get_clock().now().nanoseconds * 1e-9 - lap_t
            self.get_logger().warn(f"👻レース開始を検知（lap_time={lap_t:.2f}s）→ 再生開始")

    def _tick(self):
        if self.t0 is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        out = V2XVehiclePositionArray()
        stamp = self.get_clock().now().to_msg()
        out.header.stamp = stamp
        out.header.frame_id = "map"
        for vid, a in self.tracks.items():
            if t < a[0, 0] or t > a[-1, 0]:
                continue        # 記録の範囲外は出さない（存在しない相手を作らない）
            v = V2XVehiclePosition()
            v.header.stamp = stamp
            v.header.frame_id = "map"
            v.vehicle_id = vid
            v.position.x = float(np.interp(t, a[:, 0], a[:, 1]))
            v.position.y = float(np.interp(t, a[:, 0], a[:, 2]))
            v.position.z = float(np.interp(t, a[:, 0], a[:, 3]))
            out.vehicles.append(v)
        self.pub.publish(out)
        self.n += 1
        if self.n % 120 == 0:
            self.get_logger().info(f"👻t={t:.0f}s 相手 {len(out.vehicles)} 台")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", required=True)
    ap.add_argument("--rate", type=float, default=12.0)   # 実測の V2X は 12.3 Hz
    ap.add_argument("--ids", default="")
    a = ap.parse_args()
    rclpy.init()
    n = V2XGhost(a.track, a.rate, [s for s in a.ids.split(",") if s])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
