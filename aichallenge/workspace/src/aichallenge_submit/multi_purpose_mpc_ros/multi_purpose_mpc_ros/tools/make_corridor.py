"""Generate corridor.csv (x_m,y_m,ub_m,lb_m) for whichever racing line is in use.

bt_navigator clamps its overtake offset with this file:
    allowed = min(offset_d, corridor_ub - corridor_margin)
The ub/lb are the free distance to the wall measured **from the reference line it
is offsetting**. The shipped corridor.csv was measured along traj_mincurv.csv, so
the moment the reference line moves, the clamp is reading room from the wrong
place and lets through an offset the car cannot take. Regenerate it whenever the
line changes.
"""
import csv, sys
import numpy as np
from scipy.ndimage import distance_transform_edt

ENV = '/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/'

# 占有格子は env の pgm から直に読む（以前はスクラッチパッドの occ.npy に依存していて、
# セッションが変わると再生成できなかった）。128未満=占有。
from PIL import Image
occ = np.array(Image.open(ENV + 'occupancy_grid_map.pgm')) < 128
H, W = occ.shape
RES, OX, OY = 0.1, 89608.69387016428, 43117.15165326744

def free_at(x, y):
    c = np.clip(((x - OX) / RES).astype(int), 0, W - 1)
    r = np.clip((H - 1 - (y - OY) / RES).astype(int), 0, H - 1)
    inb = (x >= OX) & (x < OX + W * RES) & (y >= OY) & (y < OY + H * RES)
    return (~occ[r, c]) & inb

DIST = distance_transform_edt(~occ) * RES
MPC_SAFETY_MARGIN = 0.906     # config.yaml bicycle_model.safety_margin

def clearance(x, y):
    fc = (x - OX) / RES
    fr = (H - 1) - (y - OY) / RES
    c0 = np.clip(fc.astype(int), 0, W - 2); r0 = np.clip(fr.astype(int), 0, H - 2)
    tx = np.clip(fc - c0, 0, 1); ty = np.clip(fr - r0, 0, 1)
    return ((DIST[r0, c0] * (1 - tx) + DIST[r0, c0 + 1] * tx) * (1 - ty)
            + (DIST[r0 + 1, c0] * (1 - tx) + DIST[r0 + 1, c0 + 1] * tx) * ty)

def ray(x, y, dx, dy, maxd=12.0, step=0.02):
    """How far the car may shift along (dx,dy) before its TRUE clearance drops
    below the margin the MPC enforces.

    Deliberately not a single ray to the first occupied cell: that is the
    distance to the wall *in one direction*, which in a corner badly overstates
    how much room there is (median 3.40 m by ray vs 2.44 m true clearance on this
    track). bt_navigator then clamps to an offset the MPC will not execute, and
    the car oscillates without ever getting alongside.
    """
    n = len(x)
    d = np.zeros(n)
    alive = np.ones(n, bool)
    t = 0.0
    while t < maxd:
        t += step
        ok = clearance(x + dx * t, y + dy * t) >= MPC_SAFETY_MARGIN
        newly = alive & ~ok
        d[newly] = t - step
        alive &= ok
    d[alive] = maxd
    return d

src, dst = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(ENV + src)))
x = np.array([float(r['x_m']) for r in rows])
y = np.array([float(r['y_m']) for r in rows])
tan = np.arctan2(np.r_[y[1:], y[0]] - y, np.r_[x[1:], x[0]] - x)
nlx, nly = -np.sin(tan), np.cos(tan)          # left normal

# bt_navigator computes room = corridor_ub - corridor_margin, so add the margin
# back on: the subtraction then lands exactly on the usable shift computed above,
# and the file still reads as a distance from the line to the wall.
# 【0.91 -> 1.30・2026-08-08 実測で修正】racing.yaml の corridor_margin と同じ値でなければ
# ならない。ここで足す値と bt_navigator が引く値がずれると、その差がそのまま走路幅の
# 取りこぼしになる。実際 racing.yaml は 2026-08-01 に 0.91 -> 1.30 へ上げられていたのに
# こちらが 0.91 のまま取り残されていた:
#     生成:  ub = ray + 0.91
#     使用:  room = ub - 1.30 = ray - 0.39
# 片側 0.39m、左右で **0.78m の走路幅を毎周捨てていた**。ray() は「真のクリアランスが
# MPC_SAFETY_MARGIN を割るまで何m寄れるか」なので、揃えれば room はちょうど ray に一致する。
BT_CORRIDOR_MARGIN = 1.30     # racing.yaml corridor_margin と必ず一致させること
ub = ray(x, y, nlx, nly) + BT_CORRIDOR_MARGIN
lb = -(ray(x, y, -nlx, -nly) + BT_CORRIDOR_MARGIN)

with open(ENV + dst, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['x_m', 'y_m', 'ub_m', 'lb_m'])
    for i in range(len(x)):
        w.writerow(['%.4f' % x[i], '%.4f' % y[i], '%.4f' % ub[i], '%.4f' % lb[i]])

print('%s -> %s  (%d points)' % (src, dst, len(x)))
print('  ub: min %.2f med %.2f max %.2f' % (ub.min(), np.median(ub), ub.max()))
print('  lb: min %.2f med %.2f max %.2f' % (lb.max(), np.median(lb), lb.min()))
print('  width: min %.2f med %.2f' % ((ub - lb).min(), np.median(ub - lb)))
room_l = ub - BT_CORRIDOR_MARGIN
room_r = -lb - BT_CORRIDOR_MARGIN
print('  room after bt_navigator subtracts corridor_margin: left med %.2f / right med %.2f'
      % (np.median(room_l), np.median(room_r)))
print('  fraction of track where an overtake (1.45 m) fits on at least one side: %.1f%%'
      % (100 * ((room_l >= 1.45) | (room_r >= 1.45)).mean()))
print('  offset_d 1.80 m achievable on: %.1f%% of the track'
      % (100 * ((room_l >= 1.80) | (room_r >= 1.80)).mean()))
