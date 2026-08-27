#!/usr/bin/env python3
"""走行線の変種: 参照線（t48）を法線方向に s ごとのオフセット d(s) だけずらした ReferenceArrays を作る。
core は触らない（サロゲート側だけ）。幅 ub/lb は新しい点からレイで測り直す（ノードと同じ作り）。

    knots = [(s, d_m), ...]   左が正。指定の無い s は 0。周期的に線形補間（両端の間も補間）。
    ref2 = shifted_ref(ref, knots)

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
    """節点を周期的に線形補間して各 s の横オフセットを返す。節点が無ければ 0。"""
    if not knots:
        return np.zeros_like(s)
    ks = np.array(sorted(knots), dtype=float)
    xs = np.concatenate([ks[:, 0] - total, ks[:, 0], ks[:, 0] + total])
    ys = np.concatenate([ks[:, 1], ks[:, 1], ks[:, 1]])
    return np.interp(s, xs, ys)


def shifted_ref(ref, knots):
    total = float(ref.s[-1] + (ref.s[1] - ref.s[0]))
    d = offset_profile(ref.s, knots, total)
    x = ref.x - np.sin(ref.psi) * d
    y = ref.y + np.cos(ref.psi) * d
    if not np.any(d):
        return ref                       # ずらし無しは base と同一（陽性対照）
    # 方位・曲率は「元の値 ＋ ずらしによる差分」（勾配で作り直すと base とずれるため）。
    def geom(px, py):
        gx = np.gradient(px); gy = np.gradient(py)
        p = np.unwrap(np.arctan2(gy, gx)); dd = np.hypot(gx, gy)
        return p, np.gradient(p) / np.maximum(dd, 0.3)
    p0, k0 = geom(ref.x, ref.y); p1, k1 = geom(x, y)
    psi = ref.psi + (p1 - p0)
    # 曲率は平行曲線の式 κ' = κ/(1 − d·κ)（左が正・内側へ寄せると増える）。数値微分は雑音が大きく符号も csv と逆。
    kappa = np.clip(ref.kappa / np.clip(1.0 - d * ref.kappa, 0.3, None), -0.575, 0.575)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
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
    p = Path(spec)
    if p.exists():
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
