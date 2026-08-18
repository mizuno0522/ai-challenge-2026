#!/usr/bin/env python3
"""相手役を「指定した地点で」止めて障害物にする。詰まりの再現ハーネスの制御側。

なぜ bash 版では駄目だったか
--------------------------
blockade_sweep.bash は「前方15m以内に相手が居る」を合図に相手を止めていた。
止まる場所が毎回変わるので、広い直線で止まれば素通りし（実測: 到達から1.8秒で突破、
正味/走行=1.00）、狭い所で止まれば60秒以上詰まる。**同じ設定でも結果が別物**になり、
A/B の判定に使えなかった。ここでは相手の弧長位置 s を見て、指定した窓に入った
瞬間に止める。

自車は ROS_DOMAIN_ID=1、相手役は 2 で走っている。相手の位置は自車の V2X に
載っているので購読は domain 1 だけでよく、相手のパラメータ設定だけ subprocess で
domain 2 へ投げる。

使い方（autoware-command コンテナの中で）:
    python3 blockade_ctl.py --at 120 --window 15 --block 60 --trials 3
      --at      止めたい地点の弧長 s[m]（レースラインの s。T番号は course_map.py 参照）
      --window  s の許容幅[m]
      --block   止めておく時間[s]
      --trials  試行回数
"""
import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from v2x_msgs.msg import V2XVehiclePositionArray

TRAJ = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/"
                    "env/final_ver3/traj_mincurv_opt2.csv")
PP_NODE = "/simple_pure_pursuit_node"
RIVAL_DOMAIN = "2"


def set_rival_speed(v):
    env = dict(os.environ, ROS_DOMAIN_ID=RIVAL_DOMAIN)
    subprocess.run(["ros2", "param", "set", PP_NODE, "hard_speed_limit", str(v)],
                   env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   timeout=30)


class Ctl(Node):
    def __init__(self, args):
        super().__init__("blockade_ctl")
        t = np.loadtxt(TRAJ, delimiter=",", skiprows=1)
        keep = np.r_[True, np.diff(t[:, 0]) > 1e-6]
        t = t[keep]
        self.S, self.X, self.Y = t[:, 0], t[:, 1], t[:, 2]
        self.total = float(self.S[-1])
        self.args = args
        self.ego = None
        self.rival = None
        self.create_subscription(Odometry, "/localization/kinematic_state",
                                 lambda m: setattr(self, "ego", m.pose.pose.position), 1)
        self.create_subscription(V2XVehiclePositionArray, "/v2x/vehicle_positions",
                                 self._rivals, 1)

    def _rivals(self, msg):
        for v in msg.vehicles:
            if v.vehicle_id != "d1":
                self.rival = v.position

    def s_of(self, p):
        i = int(np.argmin((self.X - p.x) ** 2 + (self.Y - p.y) ** 2))
        return float(self.S[i])

    def gap_ahead(self):
        """相手が自車の何m前か（周回を考慮）。負なら後ろ。"""
        se, sr = self.s_of(self.ego), self.s_of(self.rival)
        d = (sr - se) % self.total
        return d if d <= self.total / 2 else d - self.total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--at", type=float, required=True, help="止めたい地点の s[m]")
    ap.add_argument("--window", type=float, default=15.0)
    ap.add_argument("--block", type=float, default=60.0)
    # 【這行水準・2026-08-18】race188 の解剖（ピア）で、楔の入口の相手は「死体」ではなく
    # 2.2m/s で這う車だったと判明。入口の再現には --speed 2.0、袋の再現には既定 0.05。
    ap.add_argument("--speed", type=float, default=0.05,
                    help="窓内での相手の速度[m/s]。0.05=静止(既定) / 2.0=這行(188の入口)")
    ap.add_argument("--trials", type=int, default=3)
    ap.add_argument("--restore", type=float, default=3.89)
    ap.add_argument("--max-wait", type=float, default=180.0)
    ap.add_argument("--min-gap", type=float, default=2.0,
                    help="止める瞬間に相手が自車より前にいてほしい最小距離[m]")
    # 【至近で止めること・2026-08-04 実測で修正】
    # 一度ここを 200m まで緩めたが、それだと相手が9〜23m先で止まり、こちらは普通に
    # 走りながら避けて通過してしまう（実測: baseline が1.6〜3.0秒で突破、正味/走行0.96）。
    # 再現したいのは「至近で追従していて相手が止まり、こちらも止まって出られない」
    # 状況なので、車間が詰まっているときだけ止める。
    # ⚠️ 以前この条件でタイムアウトしたのは、相手が USE_STUCK_RECOVERY=false で
    # 永久スタックしていたためで、条件のせいではなかった（Makefile 側で修正済み）。
    ap.add_argument("--max-gap", type=float, default=7.0)
    args = ap.parse_args()

    rclpy.init()
    node = Ctl(args)
    try:
        for k in range(args.trials):
            print(f"===== TRIAL {k+1}/{args.trials}: s={args.at}±{args.window}m で止める =====",
                  flush=True)
            set_rival_speed(args.restore)
            t0 = time.time()
            last_dbg = [0.0]
            ok = False
            while time.time() - t0 < args.max_wait:
                rclpy.spin_once(node, timeout_sec=0.2)
                if node.ego is None or node.rival is None:
                    continue
                sr = node.s_of(node.rival)
                gap = node.gap_ahead()
                if time.time() - last_dbg[0] > 10.0:
                    last_dbg[0] = time.time()
                    print(f"      待機中: 相手 s={sr:.0f}m / 自車の {gap:+.0f}m 前", flush=True)
                if (abs((sr - args.at + node.total / 2) % node.total - node.total / 2)
                        <= args.window and args.min_gap <= gap <= args.max_gap):
                    set_rival_speed(args.speed)
                    print(f"----- rival stopped at s={sr:.0f}m (自車の {gap:.1f}m 前) -----",
                          flush=True)
                    ok = True
                    break
            if not ok:
                print("----- 条件を満たせずタイムアウト。この試行は捨てる -----", flush=True)
                continue
            t1 = time.time()
            while time.time() - t1 < args.block:
                rclpy.spin_once(node, timeout_sec=0.2)
            set_rival_speed(args.restore)
            print("----- rival released -----", flush=True)
            t2 = time.time()
            while time.time() - t2 < 8.0:
                rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        set_rival_speed(args.restore)
        node.destroy_node()
        rclpy.shutdown()
    print("===== BLOCKADE DONE =====", flush=True)


if __name__ == "__main__":
    main()
