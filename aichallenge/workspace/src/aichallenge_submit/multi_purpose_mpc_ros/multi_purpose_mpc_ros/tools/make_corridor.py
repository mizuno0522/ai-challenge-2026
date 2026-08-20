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
    """参照点における壁までの真の距離[m]（距離変換の双線形補間）。

    ⚠️【格子の外は 0 を返す・2026-08-20 に追加】以前は np.clip で添字を丸めるだけで、
    **格子の外へ出たレイが縁のセルの値を読んでいた**。free_at() には in-bounds の
    判定があるのに、こちらには無かった。
    実害（corridor_t48.csv の row12、走行線 traj_mincurv_t48 で再現）:
        参照線が格子の下端 OY=43117.15 のわずか 0.7m 上にあり、左法線が **格子の外**へ出る。
        t=4.0m で fr=760（H=759 なので範囲外）だが clip で r0=757 の値 1.38m を読み、
        「まだ空いている」と判定してレイが maxd=12.0 まで走破。
        ub = 12.00 + 1.30 = **13.30m**（真値は 3.84+1.30 = 5.14m）を申告していた。
        bt_navigator は room = ub - 1.30 = 12.00m まで出してよいと解釈する。
        ⚠️実際には offset_d(1.80) で頭打ちになるので実害は出ていない可能性が高いが、
        **申告が真値の3倍**である以上、線を引き直すたびに危険な地点で再発しうる。
    格子の外は「走行可能とわかっていない」ので、占有と同じ 0 を返すのが安全側。
    """
    fc = (x - OX) / RES
    fr = (H - 1) - (y - OY) / RES
    inb = (fc >= 0) & (fc < W - 1) & (fr >= 0) & (fr < H - 1)
    c0 = np.clip(fc.astype(int), 0, W - 2); r0 = np.clip(fr.astype(int), 0, H - 2)
    tx = np.clip(fc - c0, 0, 1); ty = np.clip(fr - r0, 0, 1)
    val = ((DIST[r0, c0] * (1 - tx) + DIST[r0, c0 + 1] * tx) * (1 - ty)
           + (DIST[r0 + 1, c0] * (1 - tx) + DIST[r0 + 1, c0 + 1] * tx) * ty)
    return np.where(inb, val, 0.0)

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

MIN_TANGENT_STEP = 0.30   # [m] これ未満の刻みからは向きを取らない


def tangents(x, y):
    """各点の進行方向[rad]。前方差分だが、刻みが短すぎる点は次の点まで飛ばす。

    【2026-08-12 race97 の壁接触2件33秒の真因】ラインは閉じておらず、**末尾点は先頭点の
    0.0855m 手前**にある。素朴な巡回前方差分 atan2(y[0]-y[-1], x[0]-x[-1]) はこの 8.5cm の
    刻みから向きを取るため、最終行だけ接線が隣接から 94° ずれる:

        row347→348 -94.2°   row348→349 -95.9°   row349→0(使用) -2.3°   row0→1 -101.8°

    法線が 94° 回るので「左右」のレイがコース方向へ飛び、corridor_t48.csv の row349(s≈343)
    は ub 13.30m(実 4.20m) / lb 9.44m(**実 2.10m**) を申告していた。bt_navigator は
    room = ub - corridor_margin でオフセットをクランプするので、実際は右へ 0.80m しか
    出られない地点で **8.14m まで出してよい**ことになる。race97 はこの継ぎ目
    (s=342.6〜2.9) で 2 回とも右へ流れて壁に当たり、16.4秒 + 16.5秒 を失った。
    経緯: memory/race97_seam_wall_crashes.md

    ★中心差分にはしないこと。全 350 行の法線がわずかに回って**壊れていない 345 行まで
      値が動く**。ここで直したいのは縮退した刻みだけなので、正常な行の出力は 1bit も
      変えない前方差分のまま、刻みが MIN_TANGENT_STEP を割った点だけ先を見る。
    """
    n = len(x)
    tan = np.zeros(n)
    for i in range(n):
        j = (i + 1) % n
        for _ in range(n - 1):
            if np.hypot(x[j] - x[i], y[j] - y[i]) >= MIN_TANGENT_STEP:
                break
            j = (j + 1) % n
        tan[i] = np.arctan2(y[j] - y[i], x[j] - x[i])
    return tan


src, dst = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(ENV + src)))
x = np.array([float(r['x_m']) for r in rows])
y = np.array([float(r['y_m']) for r in rows])
tan = tangents(x, y)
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

# 健全性チェック: 隣接から突出した行を出す。壁は 1m 進むごとに数十cm しか動かないので、
# 前後3行の中央値から 1.5m 以上跳ねた ub/lb は幾何の破綻（接線の縮退・開口部へのレイ抜け）
# を疑う。**過大申告だけが危険**（コリドーが広すぎると出られない所へ出す）なので符号を見る。
# ★この検査があれば row349 の「右 9.44m(実 2.10m)」は生成時に落とせていた。
SPIKE_TOL = 1.5   # [m]


def spikes(v, name):
    n = len(v)
    out = []
    for i in range(n):
        nb = [v[(i + k) % n] for k in (-3, -2, -1, 1, 2, 3)]
        med = float(np.median(nb))
        if v[i] - med > SPIKE_TOL:          # 過大申告のみ
            out.append((i, v[i], med))
    if out:
        print('  ⚠️ %s が隣接中央値より %.1fm 以上大きい行が %d 件 '
              '(コリドーが広すぎる＝出られない所へ出す):' % (name, SPIKE_TOL, len(out)))
        for i, val, med in out:
            print('       row%-4d %6.2f  (隣接中央値 %.2f, +%.2f)' % (i, val, med, val - med))
    return out


bad = spikes(ub, 'ub(左)') + spikes(np.abs(lb), 'lb(右)')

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
