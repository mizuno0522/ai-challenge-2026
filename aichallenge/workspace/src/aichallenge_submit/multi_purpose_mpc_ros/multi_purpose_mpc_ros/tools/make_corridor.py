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

# 【0.906 -> 1.20・2026-08-08 実測で分離】ここは長らく config.yaml の
# bicycle_model.safety_margin (0.906) をそのまま使っていたが、**1つの数字に2つの役目**
# をやらせていた:
#     (a) QP が守る安全余裕（config.yaml 側。触ると実行可能性に直結する）
#     (b) 追い越しで車体中心が壁にどこまで寄ってよいか（ここ）
# (b) を 0.906 にすると、コリドーは「車体中心が壁から 0.906m」の位置を合法と申告する。
# 車体は全幅 1.30m(半幅0.650) / 全長 2.064m・base_link から前端 1.554m なので、
# コーナーでヨーが付くと実効的な張り出しが半幅を超え、0.906m では足りない。
#
# t48 ライン（T4/T8 を壁から 0.3m 離した版）で走った race46/race47 を mcap の
# 急減速(-20m/s²超)で調べたところ、**T4/T8 の壁衝突は消えていなかった**。
# 衝撃の瞬間は全て「参照線から 1.1〜1.4m 外へ出た状態」で、壁までは 0.87〜1.11m:
#     壁0.87m 線から1.36m 🔄Overtake / 壁0.99m 線から1.17m 🔄Overtake
#     壁1.11m 線から1.12m 🔄Overtake / 壁0.92m 線から1.39m 🚗💨Follow
# 一方、線から 0.25〜0.47m しか外れていない衝撃は壁まで 1.9〜2.6m あり接触していない。
# **線に乗っている限り当たらない。当たるのは横に出たとき**で、その到達点はこの床が決める。
#
# ⚠️ ラインを壁から離す方向は無効。1.1〜1.4m の横ずれに対して線を 0.3〜0.5m 動かしても
#    届かず、t48 は eval で +4.79秒/6周 のコストが実測済み。同じ手法の候補は全て却下した。
#
# 床を上げるコストは小さい（t48 ラインでの実測）:
#     床      左room中央 右room中央 幅min  1.45mが片側に入る  1.80m
#     0.906     2.62      2.23     2.46      99.7%          99.1%
#     1.20      2.29      1.93     1.82      99.1%          96.6%   <- 採用
#     1.35      2.14      1.77     1.52      98.0%          95.1%
# 追い越しが入る区間は 0.6ポイントしか減らない。コリドーは追い越しの律速ではない。
WALL_CLEARANCE_FLOOR = 1.20   # 車体中心が壁へ寄ってよい下限[m]。config.yaml とは独立

def clearance(x, y):
    fc = (x - OX) / RES
    fr = (H - 1) - (y - OY) / RES
    c0 = np.clip(fc.astype(int), 0, W - 2); r0 = np.clip(fr.astype(int), 0, H - 2)
    tx = np.clip(fc - c0, 0, 1); ty = np.clip(fr - r0, 0, 1)
    return ((DIST[r0, c0] * (1 - tx) + DIST[r0, c0 + 1] * tx) * (1 - ty)
            + (DIST[r0 + 1, c0] * (1 - tx) + DIST[r0 + 1, c0 + 1] * tx) * ty)

def ray(x, y, dx, dy, maxd=12.0, step=0.02):
    """How far the car may shift along (dx,dy) before its TRUE clearance drops
    below WALL_CLEARANCE_FLOOR.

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
        ok = clearance(x + dx * t, y + dy * t) >= WALL_CLEARANCE_FLOOR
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
# WALL_CLEARANCE_FLOOR を割るまで何m寄れるか」なので、揃えれば room はちょうど ray に一致する。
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
