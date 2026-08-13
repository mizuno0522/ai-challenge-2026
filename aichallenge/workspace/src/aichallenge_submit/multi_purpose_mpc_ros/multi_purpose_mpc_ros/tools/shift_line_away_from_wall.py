#!/usr/bin/env python3
"""参照線を、壁が近い区間だけ壁と反対側へずらす。

なぜ要るのか（2026-08-14）
--------------------------
**単独・線上・全開のまま壁に衝突する**事象を追い、原因がここだと特定した。
利用者の目視（「T1からT2の間 s=40 くらいで壁に接触」）と一致する。

  夜間バッチ41本を30Hzで走査して見つけた急減速（0.8秒以内に v>7 → v<4）**13件**:
    ・実減速の中央 **-6.5 m/s²**（MPC の a_min は -2.5 ＝ 制御では出せない）
    ・衝突中も速度指令 9.17-9.60 / 加速指令 +1.37（**全開のまま**）＝ 制動ではなく衝突
    ・**13件すべてで車は線の上**（|lat| 中央 0.33m、コリドー許容 2.76m、超過 0/13）
    ・ヨー誤差は小さい（-10〜+2度）
    ・10/13 は最寄り他車 15m 以上 ＝ **単独**。追い越しもオフセットも無関係
    ・発生地点は s=32-47 に5件、s=277-281 に4件、s=321-339 に3件

  なぜ線上なのに当たるか:
    s=34-49 の左壁は 1.94-2.02m しかなく、車体半幅0.725を引くと **余裕 1.17-1.31m**。
    一方、清走・直線での横位置の標準偏差は **0.33-0.64m**（8/12以降どのレースでも）。
    ＝ **2σ で余裕を食い切る**。利用者によると 2026-08-07 のシミュレータ更新で
    車両がふらつくようになっており、この区間が最初に破綻する。

  ⚠️ この区間は全周でも狭いほう（線上の全方位クリアランス 中央2.14m に対し 1.84-1.96m）
     だが「特別に狭い」わけではない。効いているのは**余裕とふらつきの比**。

やること
--------
狭い帯（左壁<2.2m が連続する row 34-62 = s=34.9-62.9）で線を右へ SHIFT_M ずらし、
前後 TAPER_ROWS 行で raised-cosine により滑らかに繋ぐ。右壁は 5.3m あるので余裕は十分。

corridor_t48.csv も同時に更新する（x,y は同じだけ動かし、ub/lb は幾何的に補正）:
    p' = p + δ·n  →  ub' = ub - δ,  lb' = lb - δ     （δ<0 が右）
再測定はしない。壁が局所的に直線なら厳密で、再測定に伴う別系統の誤差が入らない。

使い方:
    python3 shift_line_away_from_wall.py           # 検算のみ
    python3 shift_line_away_from_wall.py --write   # traj と corridor を書き換える
"""
import math
import os
import sys

import numpy as np

ENV = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "..", "env", "final_ver3"))
TRAJ = os.path.join(ENV, "traj_mincurv_opt2.csv")
COR = os.path.join(ENV, "corridor_t48.csv")

CORE = (34, 62)      # ずらす中核の row 範囲（両端含む）
TAPER_ROWS = 8       # 前後この行数で 0 へ戻す
SHIFT_M = -0.35      # 負 = 右（左壁から離れる）
HALF_W = 0.725


def shift_profile(n):
    d = np.zeros(n)
    a, b = CORE
    for i in range(n):
        if a <= i <= b:
            d[i] = SHIFT_M
        elif a - TAPER_ROWS <= i < a:
            u = (i - (a - TAPER_ROWS)) / TAPER_ROWS
            d[i] = SHIFT_M * (1 - math.cos(math.pi * u)) / 2
        elif b < i <= b + TAPER_ROWS:
            u = (i - b) / TAPER_ROWS
            d[i] = SHIFT_M * (1 + math.cos(math.pi * u)) / 2
    return d


def geom(x, y):
    n = len(x)
    s = np.zeros(n)
    for i in range(1, n):
        s[i] = s[i - 1] + math.hypot(x[i] - x[i - 1], y[i] - y[i - 1])
    psi = np.arctan2(np.gradient(y, s), np.gradient(x, s))
    dx, dy = np.gradient(x, s), np.gradient(y, s)
    ddx, ddy = np.gradient(dx, s), np.gradient(dy, s)
    kap = (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)
    return s, psi, kap


def main():
    write = "--write" in sys.argv
    t = np.loadtxt(TRAJ, delimiter=",", skiprows=1)
    x, y = t[:, 1].copy(), t[:, 2].copy()
    cor = np.loadtxt(COR, delimiter=",", skiprows=1)
    if len(cor) != len(x):
        sys.exit(f"行数不一致: traj {len(x)} / corridor {len(cor)}")

    s0, psi0, k0 = geom(x, y)
    d = shift_profile(len(x))
    nx, ny = -np.sin(psi0), np.cos(psi0)
    x2, y2 = x + nx * d, y + ny * d
    s2, psi2, k2 = geom(x2, y2)

    ub0, lb0 = cor[:, 2].copy(), cor[:, 3].copy()
    ub2, lb2 = ub0 - d, lb0 - d

    m = d != 0.0
    print(f"ずらす行 {int(m.sum())}/{len(x)}  s={s0[m].min():.1f}-{s0[m].max():.1f}m  "
          f"最大 {abs(SHIFT_M):.2f}m（右へ）")
    print(f"\n{'row':>5}{'s':>7}{'ずらし':>8}{'左壁 前→後':>16}{'右壁 前→後':>16}"
          f"{'車体端の余裕(左)':>18}")
    for i in range(CORE[0] - TAPER_ROWS, CORE[1] + TAPER_ROWS + 1, 4):
        if not (0 <= i < len(x)):
            continue
        print(f"{i:5d}{s0[i]:7.1f}{d[i]:8.2f}{ub0[i]:8.2f}->{ub2[i]:6.2f}"
              f"{-lb0[i]:8.2f}->{-lb2[i]:6.2f}{ub2[i]-HALF_W:16.2f}m")

    print(f"\n曲率 |kappa|: 変更前 中央 {np.median(np.abs(k0)):.4f} / 最大 {np.abs(k0).max():.4f}"
          f"   変更後 中央 {np.median(np.abs(k2)):.4f} / 最大 {np.abs(k2).max():.4f}")
    d_k = np.abs(k2) - np.abs(k0)
    print(f"  ずらした区間の |kappa| 増加: 最大 {d_k[m].max():+.4f}  "
          f"（R={1/max(abs(k2[m]).max(),1e-9):.1f}m 相当）")
    step = np.hypot(np.diff(x2), np.diff(y2))
    print(f"  点間隔: 最小 {step.min():.3f}m 最大 {step.max():.3f}m（元 "
          f"{np.hypot(np.diff(x),np.diff(y)).min():.3f}-{np.hypot(np.diff(x),np.diff(y)).max():.3f}m）")
    print(f"  ずらし量の隣接差の最大 {np.abs(np.diff(d)).max():.3f}m/行（キンクの目安。0.1未満なら滑らか）")
    print(f"  周長 {s0[-1]:.2f} -> {s2[-1]:.2f}m")
    bad = (ub2 < HALF_W + 0.3) | (-lb2 < HALF_W + 0.3)
    print(f"  ⚠️ 片側の余裕が0.3m未満になる行: {int(bad.sum())}（0 であること）")

    if not write:
        print("\n（--write で書き換え）")
        return
    with open(TRAJ, "w") as f:
        f.write("s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2\n")
        for i in range(len(x2)):
            f.write(f"{s2[i]:.7f},{x2[i]:.7f},{y2[i]:.7f},{psi2[i]:.7f},"
                    f"{abs(k2[i]):.7f},{t[i,5]:.7f},{t[i,6]:.7f}\n")
    with open(COR, "w") as f:
        f.write("x_m,y_m,ub_m,lb_m\n")
        for i in range(len(x2)):
            f.write(f"{x2[i]:.4f},{y2[i]:.4f},{ub2[i]:.4f},{lb2[i]:.4f}\n")
    print(f"\n書き換えました:\n  {TRAJ}\n  {COR}")


if __name__ == "__main__":
    main()
