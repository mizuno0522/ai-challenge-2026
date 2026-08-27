#!/usr/bin/env python3
"""走行線候補を **地図だけで** 事前に間引くための指標。

今日（2026-08-27）確定した制約は「**どちらかの側が 2.50m を先読み L のあいだ保てるか**」で、
これが 0% の帯ではどんな判断規則でも追い越せない（`docs/spec/surrogate-bench.md` 7章）。
＝ 走行線をずらす候補は、**bench に投入する前にこの割合で間引ける**（1個体あたり数ミリ秒）。

現行 t48 の値（この文書を書いた時点の陽性対照）:

    s=58-78     **5.3%**    s=261-276  **0.0%**    s=333-343  39.5%    全周 35.3%

⚠️ 進行[m] を主指標にすると、この構造的な改善を見落とす。進行は交通の運でも動くが、
   **「通れる帯が増えた」は決定論**。事前登録には両方入れること。

⚠️ 単位に注意: `need=2.50` は `_side_room`（= 生の幅 − `clearance` 0.85）に対する値なので、
   **生の幅では 3.35m** を要求している（出荷しているゲートと同じ・設計意図より 0.85 厳しい）。

⚠️ **幾何の規約（左が正・κ は絶対値・探索箱は [右, 左] の順 …）は
   `line_variant.py` の docstring に一本化してある。** 走行線をいじる前に必ず読むこと
   （2026-08-27 に 2 人で 3 回間違えた箇所）。ここでは重複させない。

⚠️ この指標は**幅しか見ていない**。線がうねることの代償（`d''` ぶんの曲率＝目標速度の低下）も、
   「その帯で実際に着手するか」も見ない。実測では s=58-78 の着手は **98本で4回（0.04回/本）**で、
   **保持率を 5.3%→30.7% にしても着手は増えなかった**（`docs/retrospective_20260824-27.md`）。
   ＝ **screen は候補を捨てるためだけに使う。採る根拠にはならない。**

使い方:
    from band_coverage import coverage, report
    cov = coverage(ref.s, ref.ub, ref.lb)          # {'s58-78': 0.053, ..., 'all': 0.353}
    report(ref.s, ref.ub, ref.lb)                  # 表で出す
    python3 band_coverage.py                       # 出荷中の t48 で自己検査
"""
from __future__ import annotations

import numpy as np

# 地図の「通れない帯」のうち、走行線をずらして直したい 3 本
DEFAULT_BANDS = (("s58-78", 58.0, 78.0),
                 ("s261-276", 261.0, 276.0),
                 ("s333-343", 333.0, 343.0))

NEED = 2.50          # `_side_room` に対する要求（生の幅では +0.85）
SPAN = 15.0          # 先読み [m]（`side_room_m` の既定と同じ）
CLEARANCE = 0.85     # `side_room_clearance`


def _room(ub: np.ndarray, lb: np.ndarray, i: int, side: float,
          span: float, clearance: float) -> float:
    """`race_tactics._side_room` と同じ式。窓の**最も狭い1点**で決める。

    ⚠️ `lb` は負（右が負）で渡すこと。corridor csv の生の列と同じ向き。
    """
    n = len(ub)
    k = max(2, int(span / 0.98))
    idx = [(i + j) % n for j in range(k)]
    if side > 0:
        return max(0.0, float(np.min(ub[idx])) - clearance)
    return max(0.0, -float(np.max(lb[idx])) - clearance)


def coverage(s: np.ndarray, ub: np.ndarray, lb: np.ndarray, *,
             need: float = NEED, span: float = SPAN,
             clearance: float = CLEARANCE, bands=DEFAULT_BANDS) -> dict:
    """帯ごとの「どちらかの側が need を span のあいだ保てる」**距離割合**。

    :returns: {'s58-78': 0.053, ..., 'all': 0.353}。値は 0.0-1.0。
    """
    s = np.asarray(s, dtype=float)
    ub = np.asarray(ub, dtype=float)
    lb = np.asarray(lb, dtype=float)
    n = min(len(s), len(ub), len(lb))
    s, ub, lb = s[:n], ub[:n], lb[:n]
    # 弧長の重み。最終点は先頭へ戻る想定で 1 点ぶんを足す。
    w = np.diff(np.append(s, s[-1] + max(1e-3, s[-1] - s[-2])))
    ok = np.array([max(_room(ub, lb, i, +1.0, span, clearance),
                       _room(ub, lb, i, -1.0, span, clearance)) >= need
                   for i in range(n)])
    out = {}
    for name, a, b in bands:
        sel = (s >= a) & (s <= b)
        out[name] = float(w[sel & ok].sum() / w[sel].sum()) if w[sel].sum() > 0 else float("nan")
    out["all"] = float(w[ok].sum() / w.sum())
    return out


def line_margin(ub: np.ndarray, lb: np.ndarray) -> float:
    """線自身が走路の中で持っている**最小の余裕**[m]（左右の小さいほう）。

    ⚠️ `coverage` は「**どちらかの側**に 2.50 あるか」しか見ないので、
    **反対側の壁に張り付いた線を高く評価してしまう**（片側が広ければ通るため）。
    候補を採る前に必ずこれで足切りすること。自車半幅 0.65 + 余白が要る。
    """
    return float(min(np.min(ub), np.min(-np.asarray(lb, dtype=float))))


def coverage_ref(ref, **kw) -> dict:
    """`ReferenceArrays`（`s`/`ub`/`lb` を持つもの）をそのまま食う版。"""
    return coverage(ref.s, ref.ub, ref.lb, **kw)


def better_than(cand: dict, base: dict, bands=DEFAULT_BANDS) -> bool:
    """事前間引き用: **3 帯のどれも下げず、少なくとも 1 本を上げる**候補か。"""
    names = [b[0] for b in bands]
    return (all(cand[k] >= base[k] - 1e-9 for k in names)
            and any(cand[k] > base[k] + 1e-9 for k in names))


def report(s, ub, lb, *, label="", **kw) -> dict:
    cov = coverage(s, ub, lb, **kw)
    need = kw.get("need", NEED)
    span = kw.get("span", SPAN)
    print(f"「どちらかの側が {need:.2f} を L={span:.0f}m のあいだ保てる」距離割合"
          + (f"  [{label}]" if label else ""))
    for k, v in cov.items():
        print(f"  {k:10s} {100 * v:5.1f}%")
    return cov


def load_shipped():
    """出荷中の t48 と corridor を読む（自己検査用）。"""
    import pandas as pd
    from pathlib import Path
    # utils/surrogate/ から見て リポジトリ根は parents[2]
    base = (Path(__file__).resolve().parents[2]
            / "workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")
    t = pd.read_csv(base / "traj_mincurv_t48.csv")
    c = pd.read_csv(base / "corridor_t48.csv")
    n = min(len(t), len(c))
    return (t["s_m"].values[:n], c["ub_m"].values[:n], c["lb_m"].values[:n])


if __name__ == "__main__":
    s_, ub, lb = load_shipped()
    cov = report(s_, ub, lb, label="出荷中の t48")
    # 陽性対照: この文書を書いた時点の値を再現するか
    want = {"s58-78": 0.053, "s261-276": 0.0, "s333-343": 0.395, "all": 0.353}
    bad = [k for k, v in want.items() if abs(cov[k] - v) > 0.01]
    print("\n自己検査①（記録した値の再現）:", "OK" if not bad else f"⚠️ ずれ {bad}")

    # ⚠️ 自己検査②: **入力を動かしたら値が動くこと**。動かない道具では間引けない。
    #    線を左へ d ずらす ＝ 左の余裕が d 減り、右が d 増える。
    print("\n自己検査②（線を横へずらしたときの反応）:")
    for d in (-1.0, -0.5, 0.5, 1.0):
        c = coverage(s_, ub - d, lb - d)
        print(f"  横 {d:+.1f}m: " + "  ".join(f"{k} {100*v:5.1f}%" for k, v in c.items()))
    moved = any(abs(coverage(s_, ub - d, lb - d)["all"] - cov["all"]) > 0.005
                for d in (-1.0, 1.0))
    print("  →", "OK（反応する）" if moved else "⚠️ 反応しない＝道具が壊れている")

    # ⚠️ 自己検査③: coverage だけでは**壁に張り付いた線**を高く評価してしまう。
    print("\n自己検査③（線自身の余裕・足切り用）:")
    print(f"  出荷中の t48: 最小余裕 **{line_margin(ub, lb):.2f}m**")
    for d in (-1.0, 1.0):
        m = line_margin(ub - d, lb - d)
        ng = " ⚠️ 自車半幅 0.65 を割る＝走れない" if m < 0.65 else ""
        print(f"  横 {d:+.1f}m:      最小余裕 {m:.2f}m{ng}")
    print("  → coverage が上がっても、最小余裕が 0.65 を割る候補は捨てること。")
