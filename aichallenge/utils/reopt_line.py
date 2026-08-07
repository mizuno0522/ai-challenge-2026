#!/usr/bin/env python3
"""指定した区間だけレースラインを壁から離し、他は1点も動かさずに書き出す。

なぜ全周の再最適化ではなく局所なのか
------------------------------------
race43(2026-08-07) の敗因は T4/T8 での単独の壁衝突4件だった。実測（衝撃 -57m/s²、
相手は18m以上先）:

    t=130.6 T8 s=277 v=6.11 実クリアランス1.39m
    t=228.5 T8 s=279 v=6.37 実クリアランス1.57m
    t=270.4 T4 s=186 v=5.20 実クリアランス1.39m
    t=409.9 T8 s=268 v=6.29 実クリアランス1.02m（左壁）

参照線自体の壁余裕は全周ほぼ 1.79-1.85m で、T4/T8 だけが特別に狭いわけではない。
違うのは形で、この2つだけが「左→ハード右」のS字（T4: s=164 κ=+0.05 → s=172 κ=-0.16 /
T8: s=271 +0.13 → s=279 -0.156）。ここで追従誤差が余裕を食い潰す。勝った d2 は同じ
右コーナーを 2m 外側（lat +1.2〜+2.2）から ~5m/s で回っていた。

全周を再最適化すると、いま問題を起こしていない7コーナーぶんの挙動と、そこに乗って
いる全パラメータの調整が一度に変わる。[[racing_line_opt2_20260730]] のように壁2件で
差し戻す羽目になるので、**動かす区間を明示的に切って、外側は1点も動かさない**。

使い方:
    python3 reopt_line.py --floor 2.30 --window 160:195 --window 258:305 \
        --out env/final_ver3/traj_mincurv_t48.csv
"""
import argparse
import os

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")

AY_MAX = 18.0   # config.yaml と同じ。vx = min(V_CAP, sqrt(AY_MAX/kappa)) が元CSVと一致する
V_CAP = 9.6


def load_grid():
    """占有格子から「各点の最寄りの壁までの距離」を双線形で引ける関数を返す。"""
    import yaml
    cfg = yaml.safe_load(open(os.path.join(ENV, "occupancy_grid_map.yaml")))
    occ = np.array(Image.open(os.path.join(ENV, "occupancy_grid_map.pgm"))) < 128
    H, W = occ.shape
    res = cfg["resolution"]
    ox, oy, _ = cfg["origin"]
    dist = distance_transform_edt(~occ) * res

    def clearance(x, y):
        fc = (np.asarray(x) - ox) / res
        fr = (H - 1) - (np.asarray(y) - oy) / res
        c0 = np.clip(fc.astype(int), 0, W - 2)
        r0 = np.clip(fr.astype(int), 0, H - 2)
        tx = np.clip(fc - c0, 0, 1)
        ty = np.clip(fr - r0, 0, 1)
        return ((dist[r0, c0] * (1 - tx) + dist[r0, c0 + 1] * tx) * (1 - ty)
                + (dist[r0 + 1, c0] * (1 - tx) + dist[r0 + 1, c0 + 1] * tx) * ty)

    return clearance


def arc_and_normals(x, y):
    """周回路として弧長・接線角・法線（左が正）を出す。"""
    dx = np.gradient(np.r_[x[-1], x, x[0]])[1:-1]
    dy = np.gradient(np.r_[y[-1], y, y[0]])[1:-1]
    psi = np.arctan2(dy, dx)
    seg = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
    s = np.r_[0.0, np.cumsum(seg)[:-1]]
    return s, psi, -np.sin(psi), np.cos(psi)


def curvature(x, y):
    """周期境界で符号付き曲率を出す（左が正）。"""
    x3, y3 = np.r_[x[-2:], x, x[:2]], np.r_[y[-2:], y, y[:2]]
    dx, dy = np.gradient(x3), np.gradient(y3)
    ddx, ddy = np.gradient(dx), np.gradient(dy)
    k = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-12)
    return k[2:-2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=os.path.join(ENV, "traj_mincurv_opt2.csv"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--floor", type=float, default=2.30,
                    help="窓の内側で確保する壁までの最小距離[m]")
    ap.add_argument("--window", action="append", required=True,
                    help="動かす区間 s_lo:s_hi （複数可）")
    ap.add_argument("--taper", type=float, default=12.0,
                    help="窓の外側で 0 へ戻すまでの長さ[m]")
    ap.add_argument("--smooth", type=float, default=40.0, help="横移動の平滑化の重み")
    ap.add_argument("--length", type=float, default=0.0,
                    help="1周の距離を伸ばさない向きの重み。壁から離すと必ず遠回りになるので、"
                         "曲率と距離のどちらを取るかをここで決める")
    ap.add_argument("--kappa-max", type=float, default=0.190,
                    help="許す最大曲率[1/m]。壁から離すと必ずどこかで半径が詰まるので、"
                         "元のライン(0.184=R5.43m)から大きく悪化しないよう蓋をする")
    args = ap.parse_args()

    base = np.loadtxt(args.base, delimiter=",", skiprows=1)
    x0, y0 = base[:, 1].copy(), base[:, 2].copy()
    n = len(x0)
    clearance = load_grid()
    s, _, nx, ny = arc_and_normals(x0, y0)
    L = s[-1] + np.hypot(x0[0] - x0[-1], y0[0] - y0[-1])

    # 窓の重み: 中は1、taper で0へ落とす。0 の点は最適化に入れない＝1点も動かない
    w = np.zeros(n)
    core = np.zeros(n, bool)
    for spec in args.window:
        lo, hi = (float(v) for v in spec.split(":"))
        d = np.minimum(np.abs(s - lo), np.abs(s - hi))
        inside = (s >= lo) & (s <= hi)
        core |= inside
        d = np.where(inside, 0.0, np.minimum(d, L - d))
        w = np.maximum(w, np.clip(1.0 - d / args.taper, 0.0, 1.0))
    free = np.flatnonzero(w > 0)
    print(f"動かす点: {len(free)}/{n}  (s={s[free].min():.0f}..{s[free].max():.0f} を含む区間)")

    # その法線上で到達できる最大クリアランスを調べ、要求値がそれを超えないようにする
    probe = np.linspace(-3.5, 3.5, 141)
    reach = np.array([clearance(x0[i] + nx[i] * probe, y0[i] + ny[i] * probe).max()
                      for i in range(n)])
    base_clr = clearance(x0, y0)
    # 窓の中は floor、外へ向かって元の値へ戻す。法線上で届かない点は届く範囲まで
    floor = np.minimum(args.floor * w + base_clr * (1 - w), reach - 0.15)
    floor = np.maximum(floor, base_clr)   # 元より狭くはしない
    pinch = np.flatnonzero(core & (reach < args.floor + 0.15))
    if len(pinch):
        print(f"⚠️ 幾何的に {args.floor:.2f}m を取れない点 {len(pinch)}個: "
              f"s={s[pinch].min():.0f}..{s[pinch].max():.0f} (到達可能 "
              f"{reach[pinch].min():.2f}..{reach[pinch].max():.2f}m)")
    print(f"窓の中の現状クリアランス: 最小 {base_clr[core].min():.2f}m / "
          f"2.30m未満が {(base_clr[core] < args.floor).sum()}/{core.sum()}点")

    a0 = np.zeros(len(free))

    def build(a):
        x, y = x0.copy(), y0.copy()
        x[free] += nx[free] * a
        y[free] += ny[free] * a
        return x, y

    def path_len(x, y):
        return float(np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]])).sum())

    base_len = path_len(x0, y0)

    def cost(a):
        x, y = build(a)
        k = curvature(x, y)
        # 曲率の2乗（最小曲率）＋ 横移動の滑らかさ ＋ 遠回りの罰
        d2 = np.diff(a, 2) if len(a) > 2 else np.zeros(1)
        return float(np.sum(k ** 2) * 1e3 + args.smooth * np.sum(d2 ** 2)
                     + args.length * (path_len(x, y) - base_len) ** 2)

    def con_clr(a):
        x, y = build(a)
        return clearance(x[free], y[free]) - floor[free]

    def con_kappa(a):
        x, y = build(a)
        return args.kappa_max - np.abs(curvature(x, y)[free])

    print("最適化中...")
    # 横移動そのものを taper の重みで縛る。これが無いと窓の端でも最大まで動けてしまい、
    # 「窓の外は1点も動かさない」と言いながら隣接点の psi が 1.3度ずれる
    lim = 3.0 * w[free]
    res = minimize(cost, a0, method="SLSQP",
                   constraints=[{"type": "ineq", "fun": con_clr},
                                {"type": "ineq", "fun": con_kappa}],
                   bounds=list(zip(-lim, lim)),
                   options={"maxiter": 500, "ftol": 1e-6})
    print(f"  {res.message}")
    print(f"  制約の残差: クリアランス {con_clr(res.x).min():+.3f}m / "
          f"曲率 {con_kappa(res.x).min():+.4f}")

    x, y = build(res.x)
    clr = clearance(x, y)
    k, k0 = curvature(x, y), curvature(x0, y0)
    print(f"\n{'':14s}{'窓の中':>18s}{'全周':>18s}")
    print(f"{'壁までの最小':14s}{clr[core].min():10.2f}m (元{base_clr[core].min():5.2f}m)"
          f"{clr.min():10.2f}m (元{base_clr.min():5.2f}m)")
    print(f"{'2.30m未満の点':14s}{(clr[core]<args.floor).sum():10d}  (元{(base_clr[core]<args.floor).sum():4d} )"
          f"{(clr<args.floor).sum():10d}  (元{(base_clr<args.floor).sum():4d} )")
    print(f"{'最小半径':14s}{1/np.abs(k[core]).max():10.2f}m (元{1/np.abs(k0[core]).max():5.2f}m)"
          f"{1/np.abs(k).max():10.2f}m (元{1/np.abs(k0).max():5.2f}m)")
    print(f"横移動: 最大 {np.abs(res.x).max():.2f}m / 窓の外は {np.abs(x - x0)[w == 0].max():.3f}m")
    print(f"1周の距離: {path_len(x, y):.2f}m (元 {base_len:.2f}m, {path_len(x, y)-base_len:+.2f}m "
          f"= 9m/s で {(path_len(x, y)-base_len)/9.0:+.2f}秒/周)")

    # 書き出し。psi/kappa/vx は元CSVの列を **持ち回り、動いた点だけ差分を当てる**。
    # 元ファイルの派生列は別のパイプラインで作られていて、ここで一から計算し直すと
    # 1点も動かしていない区間まで psi が中央値0.04rad・vx が最大0.5m/s ずれる。
    # 「窓の外は1点も変えない」という前提を守るには差分で当てるしかない。
    s2, psi2, _, _ = arc_and_normals(x, y)
    _, psi2_0, _, _ = arc_and_normals(x0, y0)
    psi_out = base[:, 3] + (((psi2 - psi2_0 + np.pi) % (2 * np.pi)) - np.pi)
    sign0 = np.sign(np.where(k0 == 0, 1.0, k0))
    kappa_out = np.abs(base[:, 4] * sign0 + (k - k0))
    # 半径が詰まった点だけ速度を落とす。kappa_max=0.190 なら sqrt(18/0.190)=9.73 > 9.6 なので
    # 実際にはどの点も元の値のまま（＝速度プロファイルは不変）になるはず
    vx = np.minimum(base[:, 5], np.minimum(V_CAP, np.sqrt(AY_MAX / np.maximum(kappa_out, 1e-4))))
    print(f"派生列: psi/kappa/vx は元の列に差分を加算 "
          f"(窓の外の最大差 psi {np.abs(psi_out - base[:, 3])[w == 0].max():.2e} / "
          f"vx {np.abs(vx - base[:, 5])[w == 0].max():.2e})")
    print(f"速度プロファイル: 変化した点 {(np.abs(vx - base[:, 5]) > 1e-6).sum()}/{n}")
    out = np.column_stack([s2, x, y, psi_out, kappa_out, vx, np.zeros(n)])
    hdr = "s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2"
    np.savetxt(args.out, out, delimiter=",", header=hdr, comments="",
               fmt=["%.7f", "%.7f", "%.7f", "%.7f", "%.7f", "%.7f", "%.1f"])
    print(f"\n書き出し: {args.out}")

    # simple_trajectory_generator 用（x,y,z,quat,speed）も同じ形状で出す
    gen = args.out.replace(".csv", "_gen.csv")
    qz, qw = np.sin(psi_out / 2), np.cos(psi_out / 2)
    g = np.column_stack([x, y, np.zeros(n), np.zeros(n), np.zeros(n), qz, qw, vx])
    np.savetxt(gen, g, delimiter=",", header="x,y,z,x_quat,y_quat,z_quat,w_quat,speed",
               comments="", fmt=["%.7f"] * 7 + ["%.7f"])
    print(f"書き出し: {gen}")


if __name__ == "__main__":
    main()
