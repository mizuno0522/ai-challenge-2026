#!/usr/bin/env python3
"""参照線の変更が「正しいか」を、走行を1本も回さずに検査する。

なぜ要るか
----------
線ずらしは今日だけで3回入っている（3区間 → 9区間 → …）。毎回「狙った区間の余裕が
増えた」だけを確認しているが、**線を動かすと壊れうるのはそこではない**。

過去に実際に起きた事故:

  ・**配列の折り返し（スタートライン）で段差1.71m・折れ90°** ができ、MPC が自分から
    舵 -0.34rad を切って壁に当たった。race97×2/118/122 の4回とも同じ
    （[[offset_profile_breaks_at_array_wrap]]）
  ・**コリドーの x,y が参照線と最大0.60m ずれている**のに、コリドーの値は参照線へ
    適用される（[[corridor_lets_the_car_past_the_wall]]）
  ・狙った区間は改善したのに**全体の壁接近点は 149→223 に増えた**（3区間版・n=1）

したがって検査すべきは「狙った区間が良くなったか」ではなく:

    ① 意図した行**だけ**が動いたか（意図しない行が動いていないか）
    ② 隣接行の差が跳ねていないか（＝舵の不連続を作っていないか）
    ③ **配列の折り返しを跨いで段差が無いか**（過去4回の事故の場所）
    ④ 曲率が破綻していないか
    ⑤ 動かした線が**コリドーの内側**に収まっているか

⑤は「線を壁側から離した」つもりが、コリドーの反対側の限界を突き抜けていないかの確認。

使い方:
    # 既知の正解で較正（3区間版）
    python3 aichallenge/utils/line_change_check.py 115b87a^ 115b87a
    # 作業ツリーと比べる
    python3 aichallenge/utils/line_change_check.py 115b87a WORKTREE
"""
import argparse
import io
import math
import subprocess
import sys

import numpy as np

LINE = ("aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/"
        "env/final_ver3/traj_mincurv_opt2.csv")
CORR = ("aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/"
        "env/final_ver3/corridor_t48.csv")

# 判定のしきい値（走行前に固定）
MAX_STEP = 0.15      # [m/行] 隣接行の横位置差。これを超えたら舵の不連続を疑う
MAX_WRAP = 0.15      # [m] 折り返し（最終行→先頭行）の段差
MAX_KAPPA = 0.35     # [1/m] 曲率の絶対値。既存の最大を超えたら破綻を疑う
MIN_CORR_MARGIN = 0.10  # [m] 線がコリドーの内側に残すべき余裕


def read(rev, path):
    if rev == "WORKTREE":
        data = open(path, "rb").read()
    else:
        data = subprocess.run(["git", "show", f"{rev}:{path}"],
                              capture_output=True, check=True).stdout
    txt = io.StringIO(data.decode())
    hdr = txt.readline().strip().split(",")
    arr = np.loadtxt(txt, delimiter=",")
    return {h: arr[:, i] for i, h in enumerate(hdr)}, arr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("before")
    ap.add_argument("after")
    a = ap.parse_args()

    b, _ = read(a.before, LINE)
    c, _ = read(a.after, LINE)
    if len(b["x_m"]) != len(c["x_m"]):
        print(f"❌ 行数が違う（{len(b['x_m'])} → {len(c['x_m'])}）。"
              f"行番号での対応が取れないので、この検査器は使えない")
        return 1
    n = len(b["x_m"])

    # 各行の移動量を、変更前の法線方向で符号つきに分解する
    dx, dy = c["x_m"] - b["x_m"], c["y_m"] - b["y_m"]
    nx, ny = -np.sin(b["psi_rad"]), np.cos(b["psi_rad"])
    lat = dx * nx + dy * ny          # 横（法線）方向の移動
    lon = dx * np.cos(b["psi_rad"]) + dy * np.sin(b["psi_rad"])
    moved = np.abs(np.hypot(dx, dy)) > 1e-6

    print(f"=== 参照線の変更検査  {a.before} → {a.after}   {n}行")
    print(f"\n① 動いた行: {moved.sum()}行 / {n}")
    if moved.any():
        idx = np.where(moved)[0]
        # 連続した塊（区間）に分ける
        seg, start = [], idx[0]
        for i in range(1, len(idx)):
            if idx[i] != idx[i - 1] + 1:
                seg.append((start, idx[i - 1]))
                start = idx[i]
        seg.append((start, idx[-1]))
        print(f"   区間 {len(seg)} 個:")
        for s0, s1 in seg:
            print(f"     行{s0:3d}-{s1:3d}  s={b['s_m'][s0]:6.1f}-{b['s_m'][s1]:6.1f}m  "
                  f"横 {lat[s0:s1+1].min():+.3f}〜{lat[s0:s1+1].max():+.3f}m")
        print(f"   ⚠️ 縦方向のずれ（弧長方向・本来0のはず）: "
              f"最大 {np.abs(lon[moved]).max():.3f}m")
        print(f"   周長: {b['s_m'][-1]:.2f} → {c['s_m'][-1]:.2f}m "
              f"({c['s_m'][-1]-b['s_m'][-1]:+.2f}m)")

    print(f"\n② 隣接行の差（舵の不連続）: しきい値 {MAX_STEP}m/行")
    for tag, d in (("変更前", b), ("変更後", c)):
        step = np.hypot(np.diff(d["x_m"]), np.diff(d["y_m"]))
        # 素の間隔ではなく「移動量の差」を見る
    dstep = np.abs(np.diff(lat))
    worst = int(np.argmax(dstep))
    print(f"   移動量の隣接差 最大 {dstep.max():.3f}m/行 "
          f"(行{worst}-{worst+1}, s={b['s_m'][worst]:.1f}m)  "
          f"{'✅' if dstep.max() <= MAX_STEP else '❌ しきい値超過'}")

    print(f"\n③ ⚠️配列の折り返し（最終行→先頭行）の段差: しきい値 {MAX_WRAP}m")
    wrap = abs(lat[-1] - lat[0])
    gap_xy = math.hypot(c["x_m"][0] - c["x_m"][-1], c["y_m"][0] - c["y_m"][-1])
    gap_xy_b = math.hypot(b["x_m"][0] - b["x_m"][-1], b["y_m"][0] - b["y_m"][-1])
    print(f"   移動量の段差 {wrap:.3f}m  {'✅' if wrap <= MAX_WRAP else '❌ しきい値超過'}")
    print(f"   終端と始端の実距離 {gap_xy_b:.3f} → {gap_xy:.3f}m "
          f"({gap_xy-gap_xy_b:+.3f}m)")

    print(f"\n④ 曲率: しきい値 |κ| <= {MAX_KAPPA}")
    for tag, d in (("変更前", b), ("変更後", c)):
        k = np.abs(d["kappa_radpm"])
        print(f"   {tag} 最大 |κ| {k.max():.4f} (行{int(np.argmax(k))})")
    dk = np.abs(c["kappa_radpm"]) - np.abs(b["kappa_radpm"])
    print(f"   増加が最大の行: {dk.max():+.4f} (行{int(np.argmax(dk))}, "
          f"s={b['s_m'][int(np.argmax(dk))]:.1f}m)  "
          f"{'✅' if np.abs(c['kappa_radpm']).max() <= MAX_KAPPA else '❌ しきい値超過'}")

    # ⑥ ★地図（占有格子）から見た実際の壁までの距離
    #    ⚠️ ⑤（コリドー）は線とコリドーを一緒に動かすと余裕が変わらない＝同語反復に
    #       なりうる。壁の位置は地図から取るのが唯一の非循環な出所。
    try:
        sys.path.insert(0, "aichallenge/workspace/src/aichallenge_submit/"
                           "multi_purpose_mpc_ros/scripts")
        import mppi_overtake_iso as iso
        print("\n⑥ ★地図から見た壁までの距離（非循環な検査）")
        for tag, d in (("変更前", b), ("変更後", c)):
            L = np.array([iso.free_distance(d["x_m"][i], d["y_m"][i],
                                            d["psi_rad"][i], +1.0)
                          for i in range(n)])
            R = np.array([iso.free_distance(d["x_m"][i], d["y_m"][i],
                                            d["psi_rad"][i], -1.0)
                          for i in range(n)])
            m = np.minimum(L, R)
            print(f"   {tag} 最小 {m.min():.3f}m (行{int(np.argmin(m))}, "
                  f"s={d['s_m'][int(np.argmin(m))]:.1f}m)  "
                  f"1.5m未満 {(m < 1.5).sum()}行  2.0m未満 {(m < 2.0).sum()}行")
            if tag == "変更前":
                m_before = m
            else:
                dd = m - m_before
                worse = np.where(dd < -0.05)[0]
                print(f"   → 悪化した行 {len(worse)}行 / 改善 {(dd > 0.05).sum()}行")
                if len(worse):
                    k = worse[int(np.argmin(dd[worse]))]
                    print(f"     ★最悪の悪化 {dd[k]:+.3f}m (行{k}, "
                          f"s={d['s_m'][k]:.1f}m, {m_before[k]:.2f}→{m[k]:.2f}m)")
    except Exception as e:
        print(f"\n⑥ 地図が読めない: {type(e).__name__} {e}")

    # ⑤ コリドーとの整合
    try:
        cb, _ = read(a.before, CORR)
        cc, _ = read(a.after, CORR)
    except Exception as e:
        print(f"\n⑤ コリドー: 読めない（{type(e).__name__}）")
        return 0
    print(f"\n⑤ 線がコリドーの内側に残る余裕: しきい値 {MIN_CORR_MARGIN}m")
    print("   ⚠️ 線とコリドーを一緒に動かすと、この値は変わらない（同語反復）。"
          "壁の位置は⑥で見ること")
    for tag, ln, cr in (("変更前", b, cb), ("変更後", c, cc)):
        # コリドーの x,y は参照線とずれるので、線の各点に最近傍のコリドー行を当てる
        d2 = ((ln["x_m"][:, None] - cr["x_m"][None, :]) ** 2
              + (ln["y_m"][:, None] - cr["y_m"][None, :]) ** 2)
        j = np.argmin(d2, axis=1)
        # 最近傍コリドー点から線までの符号つき横距離
        nx2, ny2 = -np.sin(ln["psi_rad"]), np.cos(ln["psi_rad"])
        off = ((ln["x_m"] - cr["x_m"][j]) * nx2 + (ln["y_m"] - cr["y_m"][j]) * ny2)
        up = cr["ub_m"][j] - off      # 上側（左）の残り
        lo = off - cr["lb_m"][j]      # 下側（右）の残り
        m = np.minimum(up, lo)
        print(f"   {tag} 最小余裕 {m.min():+.3f}m (行{int(np.argmin(m))}, "
              f"s={ln['s_m'][int(np.argmin(m))]:.1f}m)  "
              f"余裕<{MIN_CORR_MARGIN}の行 {(m < MIN_CORR_MARGIN).sum()}行  "
              f"{'✅' if m.min() >= MIN_CORR_MARGIN else '❌ しきい値割れ'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
