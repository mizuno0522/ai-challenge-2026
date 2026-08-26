#!/usr/bin/env python3
"""検算: 記録した自車軌跡＋相手再生で戦術層を再生し、実ログの 🎯着手 と突き合わせる。

    python3 validate.py <run.npz> <autoware.log> [--tset k=v ...]

出す量:
  * ログの 🎯（着手 s・side）と、再生の OVERTAKE 遷移（s・side）の一致率（|Δs| <= 5m）
  * 再生だけにある着手／ログだけにある着手（＝サロゲートの戦術層がノードとずれている場所）
⚠️ 一致しない主因の候補: ①相手速度の推定（ノードは v2x の差分＋平滑・ここも同じ式だが時刻の刻みが違う）
   ②参照線の幅（ノードは /raw_trajectory から毎回計測、ここは load_ref のレイ）③グリッド待ちの 0 速度区間。
"""
import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import replay, _kv  # noqa: E402

RE = re.compile(r"\[(1[0-9]{9}\.[0-9]+)\].*🎯着手 s=(\d+) side=([+-]?\d+)")


def log_commits(path, t0_bag):
    out = []
    for ln in open(path, errors="ignore"):
        m = RE.search(ln)
        if m:
            out.append((float(m.group(1)) - t0_bag, float(m.group(2)), int(m.group(3))))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz"); ap.add_argument("log")
    ap.add_argument("--tset", nargs="*")
    a = ap.parse_args()
    import numpy as np
    d = np.load(a.npz)
    t0 = float(d["t0"])
    t_end = float(d["ego_t"][-1])
    logc = [c for c in log_commits(a.log, t0) if c[0] <= t_end]   # レース後（bag 終了後）の 🎯 は除く
    rep = [(t, s, tr, cl) for t, s, tr, cl in replay(a.npz, _kv(a.tset)) if tr == "COMMIT"]
    side_re = re.compile(r"side=([+-]?\d+)")
    print(f"ログ 🎯 {len(logc)} 件 / 再生 OVERTAKE 遷移 {len(rep)} 件")
    used = set(); hit = 0
    for t, s, side in logc:
        best = None
        for j, (rt, rs, _, _) in enumerate(rep):
            if j in used:
                continue
            if abs(rt - t) <= 3.0 and abs(rs - s) <= 5.0:
                best = j; break
        tag = "一致" if best is not None else "★ログのみ"
        rside = ""
        if best is not None:
            used.add(best); hit += 1
            m = side_re.search(rep[best][3])
            if m:
                rs_ = int(m.group(1)); rside = f"再生side={rs_:+d}" + ("" if rs_ == side else " ★側が違う")
        print(f"  ログ t={t:6.1f} s={s:5.0f} side={side:+d}  {tag} {rside}")
    for j, (rt, rs, tr, cl) in enumerate(rep):
        if j not in used:
            print(f"  再生 t={rt:6.1f} s={rs:5.1f}  ★再生のみ  {cl}")
    print(f"一致 {hit}/{len(logc)}")


if __name__ == "__main__":
    main()
