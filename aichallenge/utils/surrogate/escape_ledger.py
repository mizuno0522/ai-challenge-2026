#!/usr/bin/env python3
"""脱出系のテールを測る: ログの Escape 行（開始/相の切替/終了）と npz の自車 v/s から、脱出エピソードごとに
入った t/s・巡（REV→FWD の回数）・後退/前進の移動・出るまでの秒（v>3 に戻るまで）・最寄り相手距離 を並べる。

    python3 escape_ledger.py 72 73 ... （番号・~/aichallenge-archive/_cloud/20260824-2220/ と ~/aichallenge-archive/surrogate/runN.npz）
"""
import math
import re
import sys

import numpy as np

CLOUD = "/home/mizuno/aichallenge-archive/_cloud/20260824-2220"
NPZ = "/home/mizuno/aichallenge-archive/surrogate"
RX_T = re.compile(r"\[(1[0-9]{9}\.[0-9]+)\]")
RX_START = re.compile(r"Escape started \(dir=(\w+), streak=(\d+)\)")
RX_SW = re.compile(r"Escape phase switched (\w+)->(\w+) \(segment elapsed=([0-9.]+)s, travelled=([0-9.]+)m")
RX_END = re.compile(r"Reverse escape finished: (.*?) \(elapsed=([0-9.]+)s, travelled=([0-9.]+)m")


def main():
    total = []
    for n in sys.argv[1:]:
        try:
            d = np.load(f"{NPZ}/run{n}.npz")
        except FileNotFoundError:
            print(f"run{n}: npz なし"); continue
        t0 = float(d["t0"]); T = d["ego_t"]; V = d["ego_v"]; X = d["ego_x"]; Y = d["ego_y"]
        RT = d["riv_t"]; RXY = d["riv_xy"]
        eps = []; cur = None
        for ln in open(f"{CLOUD}/autoware({n}).log", errors="ignore"):
            if "mppi_controller" not in ln:
                continue
            m = RX_T.search(ln)
            if not m:
                continue
            t = float(m.group(1)) - t0
            if t > T[-1]:
                break
            ms = RX_START.search(ln)
            if ms:
                cur = dict(t=t, streak=int(ms.group(2)), sw=[], rev_m=0.0, fwd_m=0.0, cycles=0); eps.append(cur); continue
            if cur is None:
                continue
            mw = RX_SW.search(ln)
            if mw:
                a, b, sec, trav = mw.group(1), mw.group(2), float(mw.group(3)), float(mw.group(4))
                cur["sw"].append((a, b, sec, trav, t))
                if a == "REV": cur["rev_m"] += trav
                else: cur["fwd_m"] += trav
                if a == "FWD" and b == "REV": cur["cycles"] += 1
                continue
            me = RX_END.search(ln)
            if me:
                cur["end"] = t; cur["reason"] = me.group(1)[:20]; cur["rev_m"] += float(me.group(3)); cur = None
        rows = []
        for e in eps:
            k = int(np.searchsorted(T, e["t"])); k = min(k, len(T) - 1)
            kr = int(np.searchsorted(RT, e["t"])); kr = min(kr, len(RT) - 1)
            dmin = min([math.hypot(rx - X[k], ry - Y[k]) for rx, ry in RXY[kr] if np.isfinite(rx)] or [99.0])
            # 出るまで: end 以降で v>3 が 1 秒続く最初の時刻
            t_end = e.get("end", e["t"])
            m = (T >= t_end)
            tt = T[m]; vv = V[m]; out = None
            for i in range(len(tt) - 50):
                if vv[i:i + 50].min() > 3.0:
                    out = tt[i]; break
            recover = (out - e["t"]) if out is not None else float("nan")
            # 前進相の開始（REV->FWD の切替時刻）: そのときの実速度と、v が +0.2 を跨ぐまでの秒、前進相の長さ
            fwd = [(sw[4], sw[2]) for sw in e["sw"] if sw[0] == "REV" and sw[1] == "FWD"]
            fwd_end = [(sw[4], sw[2]) for sw in e["sw"] if sw[0] == "FWD"]
            v0 = cross = flen = float("nan")
            if fwd:
                tf = fwd[0][0]; kf = int(np.searchsorted(T, tf)); kf = min(kf, len(T) - 1)
                v0 = float(V[kf])
                mm = T >= tf; tt2 = T[mm]; vv2 = V[mm]
                idx = np.argmax(vv2 > 0.2) if (vv2 > 0.2).any() else None
                cross = float(tt2[idx] - tf) if idx is not None else float("nan")
                flen = fwd_end[0][1] if fwd_end else float("nan")
            e["v0"], e["cross"], e["flen"] = v0, cross, flen
            rows.append((round(e["t"]), e["streak"], e["cycles"], round(e["rev_m"], 1), round(e["fwd_m"], 1),
                         round(t_end - e["t"], 1), round(recover, 1), round(dmin, 1), e.get("reason", "?"),
                         round(e["v0"], 2), round(e["cross"], 1), round(e["flen"], 1)))
        total += [(n,) + r for r in rows]
        print(f"run{n}: 脱出 {len(rows)} 件")
        for r in rows:
            print(f"   t={r[0]:4d} streak={r[1]} 巡={r[2]} 後退{r[3]:4.1f}m 前進{r[4]:4.1f}m 脱出{r[5]:5.1f}s 復帰まで{r[6]:6.1f}s 相手{r[7]:5.1f}m {r[8]:18s} FWD開始v={r[9]:+.2f} 0跨ぎ{r[10]:4.1f}s FWD相{r[11]:4.1f}s")
    if total:
        rec = np.array([r[7] for r in total], dtype=float); ok = np.isfinite(rec)
        print(f"合計 {len(total)} 件  復帰秒 中央 {np.nanmedian(rec):.1f} p90 {np.nanpercentile(rec[ok], 90):.1f} 最大 {np.nanmax(rec):.1f}  "
              f"巡≥2 {sum(1 for r in total if r[3] >= 2)}  相手 <5m {sum(1 for r in total if r[8] < 5)}")


if __name__ == "__main__":
    main()
