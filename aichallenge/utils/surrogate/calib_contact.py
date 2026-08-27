#!/usr/bin/env python3
"""bag の実軌跡（自車 + v2x の相手）に車体長方形の重なり判定を当て、margin ごとの「接触エピソード数」を出す。
実際の接触罰（cloud_verdict の 1.39 ピン・接触）と個数が合う margin を採用する（壁判定と同じ較正の型）。

    python3 calib_contact.py run74.npz run77.npz ...
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import bodies_overlap, load_ref, _project, RivalReplay  # noqa: E402


def main():
    ref = load_ref()
    for npz in sys.argv[1:]:
        d = np.load(npz)
        rs = RivalReplay(d, reactive=False)
        T = d["ego_t"]; X = d["ego_x"]; Y = d["ego_y"]; YAW = d["ego_yaw"]
        out = {}
        for margin in (0.0, 0.275, 0.4):
            ep = 0; inside = False; log = []
            for k in range(0, len(T), 3):          # ~17Hz
                hit = False
                for rx, ry, rvx, rvy in rs.at(float(T[k])):
                    if math.hypot(rx - X[k], ry - Y[k]) > 3.5:
                        continue
                    rsp = math.hypot(rvx, rvy)
                    rpsi = math.atan2(rvy, rvx) if rsp > 0.5 else float(ref.psi[_project(ref, rx, ry)[0]])
                    if bodies_overlap(X[k], Y[k], YAW[k], rx, ry, rpsi, margin=margin):
                        hit = True; break
                if hit and not inside:
                    ep += 1; log.append((round(float(T[k]), 1), round(_project(ref, X[k], Y[k])[1])))
                inside = hit
            out[margin] = (ep, log[:6])
        print(Path(npz).stem, {m: v[0] for m, v in out.items()}, " margin0 @", out[0.0][1])


if __name__ == "__main__":
    main()
