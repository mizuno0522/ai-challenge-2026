#!/usr/bin/env python3
"""bag の制御指令（舵・速度・加速度）を npz にキャッシュする（2026-09-02）。

    python3 aichallenge/utils/cache_cmd.py [台数]      # 未キャッシュの先頭から N 台

⚠️ **`mcap_ros2` の DecoderFactory は `/control/command/control_cmd` を復号できない**
   （スキーマの encoding が `ros2idl` で、対応しているのは `ros2msg`）。**CDR を手で解く。**
   `AckermannControlCommand` は 48 バイト固定で、4 バイト境界に揃うので padding が無い:

       0  CDR ヘッダ（d[1]==1 ならリトルエンディアン）
       4  stamp.sec(i) / 8  stamp.nanosec(I)
      12  lateral.stamp / 20 **steering_tire_angle(f・正が左)** / 24 rotation_rate(f)
      28  longitudinal.stamp / 36 **speed(f)** / 40 **acceleration(f)** / 44 jerk(f)

   妥当性の確認: 舵が ±0.915 rad に収まること・acceleration の最大が `MPPI_A_MAX` と一致すること。
   ⚠️ 舵は [[mppi_publishes_inverted_gain]] のとおりゲインで割った値。**符号と相対値だけ**を使うこと。

速度は 1 台 0.4 秒・出力は 1 台 92 KB。これがあれば **bag を消しても指令の解析ができる**。
軌跡（位置・速度）は `lap1_grid.py` の `_track.npz` の側。
"""
import sys, os, struct
import numpy as np
from mcap.reader import make_reader
os.chdir("/home/mizuno/aichallenge-racingkart")

def cache_cmd(cardir):
    out = os.path.join(cardir, "_cmd.npz")
    if os.path.exists(out): return "skip"
    bag = None
    for root,_,fs in os.walk(cardir):
        for f in fs:
            if f.endswith(".mcap"): bag = os.path.join(root,f)
    if bag is None: return "nobag"
    t,st,sp,ac = [],[],[],[]
    with open(bag,"rb") as fh:
        for _,_,m in make_reader(fh).iter_messages(topics=["/control/command/control_cmd"]):
            d=m.data
            if len(d)<48: continue
            e = "<" if d[1]==1 else ">"
            steer, = struct.unpack_from(e+"f", d, 20)
            spd, acc = struct.unpack_from(e+"ff", d, 36)
            t.append(m.log_time/1e9); st.append(steer); sp.append(spd); ac.append(acc)
    if not t: return "empty"
    np.savez_compressed(out, t=np.array(t), steer=np.array(st,dtype=np.float32),
                        speed=np.array(sp,dtype=np.float32), accel=np.array(ac,dtype=np.float32))
    return "ok"

runs=[l.split("\t")[1] for l in open("output/duel4_t8vs15.manifest") if len(l.split("\t"))>=6]
todo=[f"output/{r}/d{s}" for r in runs for s in (1,2,3,4)
      if os.path.isdir(f"output/{r}/d{s}") and not os.path.exists(f"output/{r}/d{s}/_cmd.npz")]
n=int(sys.argv[1]) if len(sys.argv)>1 else 16
print(f"未キャッシュ {len(todo)} / このまわしで {min(n,len(todo))}", flush=True)
for d in todo[:n]: cache_cmd(d)
print("done")
