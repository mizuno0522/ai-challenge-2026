#!/usr/bin/env python3
"""δ不足は「接触の引き金」か、それとも全区間にある背景か。

なぜこの問いか（2026-08-22）
ピアの実測: **同程度の曝露で接触率が 5倍ばらつく**（0.62-0.68 対 2.79-3.38 件/曝露分）。
一方こちらが測った δ不足（実現舵 = 内部δの0.844倍）は**定数**で、全走行・全区間に一様に効く。
**定数は 5倍の分散を説明できない。**

なので δ不足の位置づけを決める:
  接触前の窓で δ不足が有意に大きい → 引き金の側（速度と|wire|をそろえて比較する）
  差が無い                        → **背景**。接触の分散を作っているのは別の何か
"""
import math, struct, sys
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PKG=("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
     "multi_purpose_mpc_ros")
ENV=PKG+"/env/final_ver3/"
_occ=np.array(Image.open(ENV+"occupancy_grid_map.pgm"))<128
_H,_W=_occ.shape; _RES,_OX,_OY=0.1,89608.69387016428,43117.15165326744
_D=distance_transform_edt(~_occ)*_RES
C4=[(1.554,0.650),(1.554,-0.650),(-0.510,0.650),(-0.510,-0.650)]
L=1.087; GAIN=1.639

def clr(x,y,psi):
    o=9.0
    for dx,dy in C4:
        cx=x+dx*math.cos(psi)-dy*math.sin(psi); cy=y+dx*math.sin(psi)+dy*math.cos(psi)
        c=min(max(int((cx-_OX)/_RES),0),_W-1); r=min(max(int(_H-1-(cy-_OY)/_RES),0),_H-1)
        o=min(o,_D[r,c])
    return o

def load(run):
    S,C=[],[]
    with open(f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap","rb") as f:
        rd=make_reader(f,decoder_factories=[DecoderFactory()]); dec=None
        for sch,ch,m in rd.iter_messages(topics=["/localization/kinematic_state",
                                                 "/control/command/control_cmd"]):
            t=m.log_time*1e-9
            if ch.topic.endswith("control_cmd"):
                if len(m.data)>=24: C.append((t,struct.unpack_from("<f",m.data,20)[0]))
                continue
            if dec is None: dec=DecoderFactory().decoder_for("cdr",sch)
            d=dec(m.data); p,q=d.pose.pose.position,d.pose.pose.orientation
            S.append((t,p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                      d.twist.twist.linear.x,d.twist.twist.angular.z))
    return np.array(S),np.array(C)

for run in sys.argv[1:]:
    S,C=load(run.rstrip("/"))
    t,x,y,psi,v,wz=S[:,0],S[:,1],S[:,2],S[:,3],S[:,4],S[:,5]
    wire=np.interp(t,C[:,0],C[:,1])
    cl=np.array([clr(x[i],y[i],psi[i]) for i in range(len(t))])
    real=np.full(len(t),np.nan); ok=v>2.0
    real[ok]=np.arctan(wz[ok]*L/v[ok])
    short=np.sign(wire)*(wire/GAIN-real)          # 指令方向の不足
    # 接触イベントの 0.6-1.8秒前 を「接触前窓」とする
    ev=np.where((cl[1:]<0.5)&(cl[:-1]>=0.5))[0]+1
    pre=np.zeros(len(t),bool)
    for e in ev:
        pre[(t>=t[e]-1.8)&(t<=t[e]-0.6)]=True
    m=ok&np.isfinite(short)
    aw=np.abs(wire)
    print(f"\n=== {run.split('/')[-1]}  接触イベント {len(ev)}件 ===")
    print(f"  {'v帯':>10} {'|wire|帯':>13} {'接触前 n':>9} {'δ不足':>9} | {'他 n':>7} {'δ不足':>9} {'差':>9}")
    tot=[]
    for vlo,vhi in [(2,4),(4,6),(6,20)]:
        for lo,hi in [(0.0,0.10),(0.10,0.25),(0.25,9.0)]:
            b=m&(v>=vlo)&(v<vhi)&(aw>=lo)&(aw<hi)
            a1=b&pre; a0=b&~pre
            if a1.sum()<15 or a0.sum()<15: continue
            d=np.median(short[a1])-np.median(short[a0]); tot.append(d)
            print(f"  {vlo:4.0f}-{vhi:<5.0f} {lo:5.2f}-{hi:<7.2f} {a1.sum():9d}"
                  f" {np.median(short[a1]):+9.4f} | {a0.sum():7d} {np.median(short[a0]):+9.4f}"
                  f" {d:+9.4f}")
    if tot:
        print(f"  → 層ごとの差の中央 {np.median(tot):+.4f} rad "
              f"（正の層 {sum(1 for d in tot if d>0)}/{len(tot)}）")
