#!/usr/bin/env python3
"""走行線の変種: 参照線（t48）を法線方向に s ごとのオフセット d(s) だけずらした ReferenceArrays を作る。
core は触らない（サロゲート側だけ）。幅 ub/lb は新しい点からレイで測り直す（ノードと同じ作り）。

    knots = [(s, d_m), ...]   左が正。指定の無い s は 0。周期的に線形補間（両端の間も補間）。
    ref2 = shifted_ref(ref, knots)

幾何の規約（間違えやすい・08-27 に 2 人で 3 回間違えた）:
  - 横オフセット d・ub・lb は**左が正**（ub>0 が左の空き・lb<0 が右の空き）。探索箱は [右(負), 左(正)] の順。
  - csv の kappa_radpm は**絶対値**（負の点 0/350・向きの情報なし）。実行時も |κ| しか使わないので、ここでも |κ|。
    向きが要るときは x,y から符号付きで出す（course_map.signed_curvature）。コースは約 6 割が右回り。
  - 検算は**左右両方のコーナーで**（右 s=221／左 s=120・270）。片側だけだと符号の誤りが通る。
  - 周期スプラインは節点の無い区間でうねるので、帯の外に 0 節点を 6m ごとに敷く（offset_profile が自動で行う）。

⚠️ 大きなずらし（>1.5m）は壁に寄るので、幅の再計算で ub/lb が 0 に近づく。線を変えるときは
   「各点で ub>0.85 かつ lb<−0.85」を満たすかを先に確かめる（check_margin）。
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parents[2] / "workspace/src/aichallenge_submit/multi_purpose_mpc_ros"
sys.path.insert(0, str(_PKG))
sys.path.insert(0, str(_PKG / "scripts"))
from mppi_overtake_iso import free_distance                           # noqa: E402
from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid  # noqa: E402


def offset_profile(s, knots, total):
    """節点を周期的に**3 次スプライン**で補間して各 s の横オフセットを返す（折れ線だと d'' が節点で発散する）。"""
    if not knots:
        return np.zeros_like(s)
    ks = np.array(sorted(knots), dtype=float)
    # 節点の無い区間（帯の外）は 6m ごとに 0 の節点を敷く。⚠️ これが無いと周期スプラインが帯の外の 300m で
    # ±1m 以上うねって余裕を全周で壊す（line70 の全個体が margin 0.05 で足切りになった原因）。
    fill = [(s0, 0.0) for s0 in np.arange(0.0, total, 6.0) if np.min(np.abs(((s0 - ks[:, 0]) + total / 2) % total - total / 2)) > 9.0]
    if fill:
        ks = np.array(sorted(list(map(tuple, ks)) + fill), dtype=float)
    xs = np.concatenate([ks[:, 0] - total, ks[:, 0], ks[:, 0] + total])
    ys = np.concatenate([ks[:, 1], ks[:, 1], ks[:, 1]])
    try:
        # PCHIP（単調・オーバーシュート無し）: 0 節点の区間は厳密に 0 になる（CubicSpline は帯外で ±0.2m うねり、
        # 遠い帯の保持率まで変えていた: s333-343 0.39→0.20）。
        from scipy.interpolate import PchipInterpolator
        return PchipInterpolator(xs, ys)(s)
    except Exception:
        return np.interp(s, xs, ys)


def shifted_ref(ref, knots):
    total = float(ref.s[-1] + (ref.s[1] - ref.s[0]))
    d = offset_profile(ref.s, knots, total)
    x = ref.x - np.sin(ref.psi) * d
    y = ref.y + np.cos(ref.psi) * d
    # ⚠️ ずらし無しでも曲率は数値微分で作る（変種と base を同じ作りにするため）。幅・座標は元と同一。
    # 方位・曲率は「元の値 ＋ ずらしによる差分」（勾配で作り直すと base とずれるため）。
    def geom(px, py):
        gx = np.gradient(px); gy = np.gradient(py)
        p = np.unwrap(np.arctan2(gy, gx)); dd = np.hypot(gx, gy)
        return p, np.gradient(p) / np.maximum(dd, 0.3)
    p0, k0 = geom(ref.x, ref.y); p1, k1 = geom(x, y)
    psi = ref.psi + (p1 - p0)
    # 曲率は実行時（ReferencePath._construct_path）と同じ作り: x,y を ±2 点の移動平均 → psi=atan2(次点−現点) →
    # kappa = wrap(Δpsi)/ds。平行曲線の式 κ/(1−dκ) は d が一定のときだけで、節点ごとに違う量ずらす「うねり」の
    # 曲率（d'' の項）が抜ける（ピアの指摘・A=1m L=12m で +0.27）。符号は csv と合わせる（base で相関を取る）。
    def node_kappa(px, py):
        n = len(px); k = 1               # 1m 刻みの ±1 点 ≈ 実行時の 0.6m 刻み ±2 点
        sx = np.array([np.mean(np.take(px, range(i - k, i + k + 1), mode="wrap")) for i in range(n)])
        sy = np.array([np.mean(np.take(py, range(i - k, i + k + 1), mode="wrap")) for i in range(n)])
        nx = np.roll(sx, -1) - sx; ny = np.roll(sy, -1) - sy
        p = np.arctan2(ny, nx); dp = (p - np.roll(p, 1) + math.pi) % (2 * math.pi) - math.pi
        return dp / np.maximum(np.hypot(nx, ny), 0.3)
    kn = node_kappa(x, y)
    # ⚠️ csv の kappa_radpm は**絶対値**（負の点 0/350・docs/spec/measurement-harnesses.md）。実行時も |kappa| しか
    # 使わない（v_target）。ここも絶対値にする（「csv の符号に合わせる」は左回り区間で内外が逆になる誤り・ピア指摘）。
    kappa = np.clip(np.abs(kn), 0.0, 0.575)
    seam = 3                                                    # 継ぎ目（最終点が先頭と 0.085m の重複）は csv の値で置く
    kappa[:seam] = ref.kappa[:seam]; kappa[-seam:] = ref.kappa[-seam:]
    s = ref.s.copy()   # 弧長は元の s を保つ（帯・窓のラベルを揃える。局所の伸縮は数%で無視）
    ub = np.array([free_distance(x[i], y[i], psi[i], +1.0) for i in range(len(x))])
    lb = -np.array([free_distance(x[i], y[i], psi[i], -1.0) for i in range(len(x))])
    return ReferenceArrays(x, y, (psi + math.pi) % (2 * math.pi) - math.pi, kappa, s, ub, lb,
                           _NearestWaypointGrid(x, y, 0.25))


def check_margin(ref, min_room=0.85):
    bad = [(round(float(ref.s[i]), 1), round(float(ref.ub[i]), 2), round(float(ref.lb[i]), 2))
           for i in range(len(ref.s)) if ref.ub[i] < min_room or -ref.lb[i] < min_room]
    return bad


def load_knots(spec):
    """'path.json' または 'JSON 文字列' または 's:d;s:d' 形式。"""
    if not spec:
        return []
    try:
        is_file = len(spec) < 200 and Path(spec).exists()
    except OSError:
        is_file = False
    p = Path(spec)
    if is_file:
        return [tuple(k) for k in json.loads(p.read_text())]
    if spec.strip().startswith("["):
        return [tuple(k) for k in json.loads(spec)]
    return [(float(a), float(b)) for a, b in (x.split(":") for x in spec.split(";") if x)]


if __name__ == "__main__":
    from mppi_overtake_iso import load_ref
    ref = load_ref()
    knots = load_knots(sys.argv[1] if len(sys.argv) > 1 else "")
    r2 = shifted_ref(ref, knots)
    print("節点", knots, " 幅不足点:", check_margin(r2)[:10])
    for s0 in (32, 50, 60, 66, 72, 78, 265, 273, 300, 335, 342):
        i = int(np.argmin(np.abs(ref.s - s0))); j = int(np.argmin(np.abs(r2.s - s0)))
        print(f" s={s0:3d}: base ub {ref.ub[i]:.2f} lb {ref.lb[i]:.2f} kappa {ref.kappa[i]:+.3f} | shifted ub {r2.ub[j]:.2f} lb {r2.lb[j]:.2f} kappa {r2.kappa[j]:+.3f}")
