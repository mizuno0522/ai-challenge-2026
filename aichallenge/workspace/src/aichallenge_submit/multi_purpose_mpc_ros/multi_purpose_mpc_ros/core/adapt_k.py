"""★K の自動調整（2026-08-30・T10 候補）。

【なぜ】K=512 は舵の反転を 8.7→5.0/周（−43%）に減らし、ローカルでは 30 Hz を落とさない（solve p95 15.7 ms）。
ただし予選終盤のクラウドは負荷が読めない（同時提出）。周期 30 Hz を落とすのは戻し条件なので、
K は固定せず **solve 時間で段階的に上下**させる。上げるのは長い窓で余裕があるときだけ、下げるのは短い窓で即。
判断は純関数にして試験で固定する（宿主は solve 時間の窓と現在の K を渡すだけ）。
"""
from typing import List, Optional, Sequence

import numpy as np

LEVELS_DEFAULT = (256, 384, 512, 768)


def next_k(k_cur: int, recent_ms: Sequence[float], levels: Sequence[int] = LEVELS_DEFAULT,
           down_ms: float = 20.0, up_ms: float = 10.0, short_n: int = 60, long_n: int = 600,
           allow_up: bool = True) -> Optional[int]:
    """次の K を返す（変えないなら None）。

    - 直近 short_n 本の p95 > down_ms → 1 段下げる（下限あり）。短い窓で**即**落とす。
    - 直近 long_n 本の p95 < up_ms  → 1 段上げる（上限あり・allow_up のときだけ）。長い窓で余裕が続くときだけ。
    - 窓が足りない間は何もしない。
    【往復を防ぐ・2026-08-30 実測】ローカル 3 台では K=512 の p95 が 15-19 ms、256 が 10-11 ms で、
    閾値 18/12 だと 20 秒ごとに往復した（1 レース 11 回）。段を 384 で刻み、上げは p95<10（1 段上で
    ≈+40% しても down に届かない）、窓 600 本（≈20 秒）、宿主側で下げた直後 60 秒は上げない。
    """
    levels = sorted(levels)
    if k_cur not in levels:
        # 既知の段に無い K（外から与えた値）は、最も近い段として扱う
        k_cur = min(levels, key=lambda v: abs(v - k_cur))
    i = levels.index(k_cur)
    n = len(recent_ms)
    if n >= short_n:
        p95_s = float(np.percentile(np.asarray(recent_ms[-short_n:], dtype=float), 95))
        if p95_s > down_ms and i > 0:
            return levels[i - 1]
    if allow_up and n >= long_n:
        p95_l = float(np.percentile(np.asarray(recent_ms[-long_n:], dtype=float), 95))
        if p95_l < up_ms and i < len(levels) - 1:
            return levels[i + 1]
    return None


def scaled_thresholds(k_from: int, k_to: int, down_ms: float, up_ms: float):
    """段を変えたときの目安（線形あてはめ t ≈ 3.7 + 0.023·K ms・ローカル実測）。ログ用。"""
    return 3.7 + 0.023 * k_from, 3.7 + 0.023 * k_to
