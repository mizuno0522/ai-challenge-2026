#!/usr/bin/env python3
"""コース図とコーナー番号の対応表を作る。

なぜ要るのか
------------
これまで位置を s[m]（レースライン上の距離）だけで呼んでいたので、「s=32-46 が危険」
と言われても、それがどのコーナーの入口なのか出口なのかが人と共有できなかった。
曲率からコーナーを切り出して T1..Tn の番号を振り、図と表を同じ定義で出す。

番号の定義:
    レースライン (traj_mincurv_opt2.csv) の曲率 |kappa| が KAPPA_TH を超える区間を
    コーナーとし、MERGE_GAP 以内で隣り合うものは同じコーナーに束ねる。s=0（スタート
    ライン）から進行方向に T1, T2, ... と振る。

使い方:
    python3 course_map.py [--out DIR]
"""
import argparse
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")

KAPPA_TH = 0.06     # [rad/m] 頂点がこれを超えたらコーナー（R=16.7m）
PROMINENCE = 0.025  # [rad/m] 隣の谷からこれだけ盛り上がっていれば別コーナー
MIN_SEP = 12.0      # [m] 頂点どうしがこれより近ければ同じコーナー
EDGE_TH = 0.045     # [rad/m] コーナーの入口/出口とみなす曲率
SMOOTH = 5          # 曲率の移動平均幅[点]


def signed_curvature(s, x, y, w=5):
    """x,y から符号付き曲率を出す（左旋回が正）。

    ⚠️ traj_mincurv_opt2.csv の kappa_radpm 列は **絶対値** で入っている（全点 >= 0）。
    大きさは幾何から出したものと一致するが、向きの情報が無い。曲がる向きが要る用途
    （イン/アウトの判定、コーナーの左右）でこの列を使うと全部「左」になる。
    MPC 本体は ReferencePath が waypoint から kappa を計算し直すので影響は無い
    （reference_path.py の Waypoint 生成部）。ここでも同じく幾何から出す。
    """
    # 周回路なので端を巻いて計算する。巻かないと s=0 と s=末尾で曲率が発散し、
    # そこに架空のコーナー（R=0.0m）が立つ。
    n = len(s)
    total = s[-1] + (s[-1] - s[-2])
    s3 = np.r_[s - total, s, s + total]
    x3, y3 = np.r_[x, x, x], np.r_[y, y, y]

    def sm(a):
        return np.convolve(a, np.ones(w) / w, mode="same")
    dx, dy = np.gradient(sm(x3), s3), np.gradient(sm(y3), s3)
    ddx, ddy = np.gradient(dx, s3), np.gradient(dy, s3)
    k3 = (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)
    return k3[n:2 * n]


def load_line():
    t = np.loadtxt(os.path.join(ENV, "traj_mincurv_opt2.csv"), delimiter=",", skiprows=1)
    keep = np.r_[True, np.diff(t[:, 0]) > 1e-6]   # s の重複点を落とす（勾配が発散する）
    t = t[keep]
    s, x, y, psi = t[:, 0], t[:, 1], t[:, 2], t[:, 3]
    return s, x, y, psi, signed_curvature(s, x, y)


def load_map():
    from PIL import Image
    img = np.array(Image.open(os.path.join(ENV, "occupancy_grid_map.pgm")))
    meta = {}
    for ln in open(os.path.join(ENV, "occupancy_grid_map.yaml")):
        if ln.startswith("resolution:"):
            meta["res"] = float(ln.split(":")[1])
    # origin は yaml 上ではリスト表記なので個別に拾う
    lines = open(os.path.join(ENV, "occupancy_grid_map.yaml")).read().split("\n")
    org = [float(l.strip("- ")) for l in lines if l.startswith("- ")]
    meta["origin"] = org[:2]
    return img, meta


def wall_distance(img, meta, x, y, psi, sign):
    """参照線上の点から左(sign=+1)/右(sign=-1)へレイを飛ばし、壁までの距離[m]を返す。

    ⚠️ この距離は占有格子の値で、AWSIM の実際の壁までの距離ではない。占有格子は
    車体幅ぶん膨らませてあるので、実クリアランスはおおむねこの値から 0.9m ほど引いた
    ものになる（memory: 壁ペナルティの分類）。
    """
    res, (ox, oy) = meta["res"], meta["origin"]
    H, W = img.shape
    out = np.zeros(len(x))
    for i in range(len(x)):
        nx, ny = -np.sin(psi[i]) * sign, np.cos(psi[i]) * sign
        d = 0.0
        while d < 8.0:
            d += 0.05
            j = int((x[i] + nx * d - ox) / res)
            r = H - 1 - int((y[i] + ny * d - oy) / res)
            if r < 0 or j < 0 or r >= H or j >= W or img[r, j] < 100:
                break
        out[i] = d
    return out


def find_corners(s, k):
    """曲率の山（頂点）ごとに1コーナーとして切り出す。

    区間を閾値で切ると、谷が浅い連続コーナー（s=167-312）が1つに繋がって
    145m の「コーナー」になってしまう。頂点の突出量で分けるほうが人の呼び方に近い。
    """
    from scipy.signal import find_peaks

    ks = np.convolve(k, np.ones(SMOOTH) / SMOOTH, mode="same")
    ds = float(np.median(np.diff(s)))
    peaks, _ = find_peaks(np.abs(ks), height=KAPPA_TH, prominence=PROMINENCE,
                          distance=max(1, int(MIN_SEP / ds)))
    def walk(p, step):
        """頂点から外へ歩き、曲率が EDGE_TH を割るか、谷を越えて上り返したら止める。

        単調減少を条件にすると、頂点直後の 1%程度のゆらぎで即座に止まって
        「長さ4m のコーナー」になる。谷底からの上り返し(RISE 倍)で切る。
        """
        RISE = 1.15
        i, lo = p, abs(ks[p])
        while 0 <= i + step < len(ks):
            v = abs(ks[i + step])
            if v <= EDGE_TH or v > lo * RISE:
                break
            lo = min(lo, v)
            i += step
        return i

    return [[walk(p, -1), walk(p, +1)] for p in peaks], ks


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=".")
    args = ap.parse_args()

    s, x, y, psi, k = load_line()
    img, meta = load_map()
    corners, ks = find_corners(s, k)
    L = wall_distance(img, meta, x, y, psi, +1)
    R = wall_distance(img, meta, x, y, psi, -1)

    rows = []
    for n, (a, b) in enumerate(corners, 1):
        seg = slice(a, b + 1)
        ap_i = a + int(np.argmax(np.abs(ks[seg])))
        kmax = ks[ap_i]
        left = kmax > 0
        ins = (L if left else R)[seg]
        rows.append(dict(
            no=n, s_in=s[a], s_out=s[b], s_apex=s[ap_i],
            length=s[b] - s[a], dir="左" if left else "右",
            rmin=1.0 / abs(kmax), kmax=abs(kmax),
            in_min=ins.min(), in_at_apex=(L if left else R)[ap_i],
            out_at_apex=(R if left else L)[ap_i],
            v_lim=np.sqrt(18.0 / abs(kmax)),  # ay_max=18 のときの上限
            x=x[ap_i], y=y[ap_i],
        ))

    print(f"総延長 {s[-1]:.1f} m / コーナー {len(rows)} 個 "
          f"(曲率の山: 高さ>{KAPPA_TH} / 突出>{PROMINENCE} / 間隔>{MIN_SEP}m)\n")
    hdr = f"{'No':>3} {'入口s':>6} {'頂点s':>6} {'出口s':>6} {'長さ':>5} {'向き':>4} " \
          f"{'Rmin':>6} {'イン余裕':>8} {'アウト余裕':>9} {'v上限':>6}"
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        print(f"T{r['no']:<2d} {r['s_in']:6.0f} {r['s_apex']:6.0f} {r['s_out']:6.0f} "
              f"{r['length']:5.0f} {r['dir']:>4} {r['rmin']:6.1f} {r['in_min']:8.2f} "
              f"{r['out_at_apex']:9.2f} {r['v_lim']:6.1f}")

    straights = []
    prev_end = 0.0
    for r in rows:
        if r["s_in"] - prev_end > 8.0:
            straights.append((prev_end, r["s_in"]))
        prev_end = r["s_out"]
    if s[-1] - prev_end > 8.0:
        straights.append((prev_end, s[-1]))
    print("\nストレート（コーナー間で 8m 以上あいた区間）")
    for a, b in straights:
        i0, i1 = int(np.searchsorted(s, a)), int(np.searchsorted(s, b))
        seg = slice(i0, i1)
        print(f"  s={a:5.0f}-{b:5.0f} ({b-a:5.1f} m)  左壁最小 {L[seg].min():.2f} m / "
              f"右壁最小 {R[seg].min():.2f} m")

    draw(args.out, s, x, y, k, img, meta, rows, straights)
    return rows


def draw(outdir, s, x, y, k, img, meta, rows, straights):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    res, (ox, oy) = meta["res"], meta["origin"]
    H, W = img.shape
    extent = [ox, ox + W * res, oy, oy + H * res]

    paper = "#F4F3EF"
    fig = plt.figure(figsize=(11, 13), facecolor=paper)
    gs = fig.add_gridspec(2, 1, height_ratios=[4, 1], hspace=0.16)
    ax = fig.add_subplot(gs[0], facecolor=paper)
    ax.imshow(img, cmap="gray", extent=extent, origin="upper", alpha=0.35)
    sc = ax.scatter(x, y, c=np.abs(k), cmap="viridis", s=9, zorder=3)
    plt.colorbar(sc, ax=ax, shrink=0.6, label="|kappa| [rad/m]")

    # 20m ごとの s 目盛
    for sm in range(0, int(s[-1]), 20):
        i = int(np.searchsorted(s, sm))
        ax.plot(x[i], y[i], "k+", ms=7, zorder=4)
        ax.annotate(f"{sm}", (x[i], y[i]), fontsize=7, color="k",
                    xytext=(3, 3), textcoords="offset points", zorder=5)

    # コーナー番号
    for r in rows:
        ax.annotate(f"T{r['no']}", (r["x"], r["y"]), fontsize=15, fontweight="bold",
                    color="crimson", xytext=(-16, -16), textcoords="offset points",
                    zorder=6,
                    bbox=dict(boxstyle="circle,pad=0.25", fc="white", ec="crimson", lw=1.6))

    # スタート/フィニッシュ
    ax.plot(x[0], y[0], marker="s", ms=11, color="dodgerblue", zorder=6)
    ax.annotate("START/FINISH  s=0", (x[0], y[0]), fontsize=10, color="dodgerblue",
                xytext=(8, -14), textcoords="offset points", zorder=6)
    ax.annotate("", xy=(x[6], y[6]), xytext=(x[0], y[0]),
                arrowprops=dict(arrowstyle="-|>", color="dodgerblue", lw=2), zorder=6)

    pad = 6
    ax.set_xlim(x.min() - pad, x.max() + pad)
    ax.set_ylim(y.min() - pad, y.max() + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("traj_mincurv_opt2 : corner numbering (T1..T%d) and s[m] ticks" % len(rows))
    ax.grid(alpha=0.2)

    # 下段: s に対する曲率と、コーナー/ストレートの帯
    ax2 = fig.add_subplot(gs[1], facecolor=paper)
    ax2.plot(s, k, color="#2F3640", lw=1.2)
    ax2.axhline(0, color="#2F3640", lw=0.6, alpha=0.4)
    for r in rows:
        ax2.axvspan(r["s_in"], r["s_out"], color="crimson", alpha=0.13, lw=0)
        ax2.annotate(f"T{r['no']}", (r["s_apex"], 0), fontsize=9, fontweight="bold",
                     color="crimson", ha="center", va="center",
                     bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))
    for a, b in straights:
        ax2.axvspan(a, b, color="#2A9D8F", alpha=0.10, lw=0)
    ax2.set_xlim(0, s[-1])
    ax2.set_xlabel("s [m]  (red = corner, teal = straight)")
    ax2.set_ylabel("kappa [rad/m]\n(+ = left)")
    ax2.grid(alpha=0.2)
    for ext in ("png", "svg"):
        p = os.path.join(outdir, f"course_map.{ext}")
        fig.savefig(p, dpi=130, bbox_inches="tight", facecolor=fig.get_facecolor())
        print(f"\n図を書き出した: {p}")


if __name__ == "__main__":
    main()
