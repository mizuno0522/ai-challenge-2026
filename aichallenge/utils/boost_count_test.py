# -*- coding: utf-8 -*-
"""§92 持ち弾が2発より多いときに撃ち切れるか（AWSIMなし・隔離ドメイン）。
   /awsim/status の残数を変えてコースを早送りで流し、_fire の呼び出しを直接数える。"""
import os, sys, rclpy
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
from multi_purpose_mpc_ros.boost_supervisor import BoostSupervisor

REMAIN = float(os.environ.get('REMAIN', '5'))
LAPS   = int(os.environ.get('LAPS', '6'))
V      = float(os.environ.get('V', '8.0'))

def main():
    rclpy.init(args=sys.argv)
    sup = BoostSupervisor()
    state = {'n': 0, 'remaining': REMAIN}
    orig = sup._fire
    log = []
    def fire():
        state['n'] += 1
        state['remaining'] = max(0.0, state['remaining'] - 1.0)
        orig()
    sup._fire = fire

    s_arr = sup._s; L = float(s_arr[-1]); res = sup._resolution
    t = 0.0; dt = 0.05; s = 0.0; lap = 0
    while lap < LAPS:
        s += V*dt; t += dt
        if s >= L: s -= L; lap += 1
        i = int(min(len(s_arr)-1, max(0, round(s/res))))
        od = Odometry()
        od.pose.pose.position.x = float(sup._x[i]); od.pose.pose.position.y = float(sup._y[i])
        od.twist.twist.linear.x = V
        sup._odom = od
        st = Float32MultiArray(); st.data = [0.0]*7
        st.data[sup._IDX_LAP_COUNT] = float(lap)
        st.data[sup._IDX_BOOST_REMAINING] = state['remaining']
        st.data[sup._IDX_IS_BOOSTING] = 0.0
        sup._status_cb(st)
        before = state['n']
        sup._on_timer()
        if state['n'] > before: log.append((round(t,1), round(s), lap, state['remaining']))
    print(f"持ち弾 {REMAIN:.0f} 発・{LAPS} 周・一定速 {V} m/s（周回長 {L:.0f} m）")
    print(f"  → 発火 {state['n']} 回  残 {state['remaining']:.0f}")
    for e in log: print(f"     t={e[0]:6.1f}s s={e[1]:4d}m 周{e[2]} → 残{e[3]:.0f}")
    rclpy.shutdown()

main()
