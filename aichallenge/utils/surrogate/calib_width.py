#!/usr/bin/env python3
"""ノードの 🚫通れない 行（s・side・L・幅）と、サロゲートの _side_room(同じ s, side, span=L) を突き合わせ、幅のずれを出す。

    python3 calib_width.py autoware(77).log autoware(85).log ...
"""
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import load_ref, NODE_TACTICS  # noqa: E402
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig  # noqa: E402

RX = re.compile(r"🚫通れない s=(\d+) side=([+-]?\d+) L=([0-9.]+)m 幅=([0-9.]+)<")


def main():
    ref = load_ref()
    tac = RaceTactics(TacticsConfig(**NODE_TACTICS))
    diffs = []; rows = []
    for p in sys.argv[1:]:
        for ln in open(p, errors="ignore"):
            m = RX.search(ln)
            if not m:
                continue
            s, side, L, w = float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4))
            wp = int(np.argmin(np.abs(ref.s - s)))
            sur = tac._side_room(ref, wp, side, span=L)
            diffs.append(sur - w); rows.append((s, side, L, w, sur))
    d = np.array(diffs)
    print(f"n={len(d)}  サロゲート−ノード: mean {d.mean():+.2f} median {np.median(d):+.2f} p10 {np.percentile(d,10):+.2f} p90 {np.percentile(d,90):+.2f}")
    for lo, hi in ((0, 60), (60, 120), (120, 180), (180, 240), (240, 300), (300, 345)):
        m = [(x[4] - x[3]) for x in rows if lo <= x[0] < hi]
        if m:
            print(f"  s{lo:3d}-{hi:3d}: n={len(m):3d} mean {np.mean(m):+.2f}")
    for side in (1, -1):
        m = [(x[4] - x[3]) for x in rows if x[1] == side]
        print(f"  side {side:+d}: n={len(m)} mean {np.mean(m):+.2f}")


if __name__ == "__main__":
    main()
