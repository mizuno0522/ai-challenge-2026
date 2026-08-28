#!/usr/bin/env python3
"""禁止帯 ABBA（3腕）を事前登録の線で読む（2026-08-28）。

    python3 aichallenge/utils/ban_verdict.py output/ban_abba.manifest

事前登録:
  主指標  罰**事象**/車（30秒で畳む・非先頭時のみ）と s90-120 の壁件数
  副指標  着手数（−15% 以内なら OK）・完走率・停止秒
  判定    事象/車 −1.0 以上 かつ s90-120 の壁が半減 → 採用候補（T6）
          事象が減らず着手だけ減る／停止秒が増える → 不採用。「決まらない」も正規
  陽性対照 禁止帯で見送った秒 > 0（base は 0）・相手の周回 > 0・30Hz

⚠️ 罰の**件数**は1回のスタックで膨らむので使わない（事象に畳む）。
⚠️ 順位・総秒も使わない（同一コード4台で総秒が 66秒ばらける）。
"""
import glob, json, os, re, sys
from collections import defaultdict
import numpy as np


def inc(ev, gap=30.0):
    n, prev = 0, None
    for e in sorted(ev, key=lambda x: x["race_time"]):
        if prev is None or e["race_time"] - prev > gap:
            n += 1
        prev = e["race_time"]
    return n


def commits(run):
    n = 0
    for lg in glob.glob(f"output/{run}/d*/autoware.log"):
        n += len(re.findall(r"🎯着手 s=", open(lg, errors="replace").read()))
    return n


def main(path):
    arms = defaultdict(lambda: dict(inc=[], walls=[], fin=[], ban=[], cm=[], hz=[]))
    print(f"{'腕':<7} {'走行':<16} {'Hz':>5} {'発火':>7} {'着手':>5}  車ごとの[事象/周]")
    for ln in open(path):
        f = ln.rstrip("\n").split("\t")
        if len(f) < 4:
            continue
        lab, run = f[0], f[1]
        kv = dict(x.split("=", 1) for x in f[2:] if "=" in x)
        try:
            hz = float(kv.get("hz", "nan")); ban = float(kv.get("ban", "0"))
        except ValueError:
            hz, ban = float("nan"), 0.0
        cars = []
        for p in sorted(glob.glob(f"output/{run}/d*-result-details.json")):
            o = json.load(open(p))
            ev = o.get("penalty_events", [])
            cars.append((inc(ev),
                         sum(1 for e in ev if e.get("kind") == "wall"),
                         o.get("lap_count", 0)))
        cm = commits(run)
        note = ""
        if hz < 30.0:
            note += " ⚠️30Hz未満"
        # ★処置の発火は腕の種類で見る列が違う。禁止帯は `ban`（秒）、畳み帯は
        #   `fold`（回数）。⚠️ 2026-08-28 に `ban` だけを見て、畳み帯の 8本を
        #   「無処置」として全部捨てた（実際は 5-8回 発火していた）。
        #   **陽性対照は処置ごとに見る列が違う。**
        try:
            fold = float(kv.get("fold", "0"))
        except ValueError:
            fold = 0.0
        fired = max(ban, fold)
        if lab != "base" and fired <= 0:
            note += " ⚠️発火0＝無処置"
        if lab == "base" and fired > 0:
            note += " ⚠️base で発火"
        print(f"{lab:<7} {run:<16} {hz:5.1f} {fired:7.1f} {cm:5d}  "
              + "  ".join(f"[{a}/{c}]" for a, _, c in cars) + note)
        if note:
            continue
        a = arms[lab]
        a["ban"].append(fired); a["cm"].append(cm); a["hz"].append(hz)
        for i, w, c in cars:
            a["inc"].append(i); a["walls"].append(w); a["fin"].append(1 if c >= 6 else 0)

    print()
    base = arms.get("base")
    for lab, a in arms.items():
        if not a["inc"]:
            print(f"{lab}: 使える走行なし"); continue
        line = (f"{lab:<7} 車 n={len(a['inc']):2d}  事象/車 **{np.mean(a['inc']):.2f}** "
                f"（中央 {np.median(a['inc']):.1f}）  壁/車 {np.mean(a['walls']):.2f}  "
                f"6周到達 {sum(a['fin'])}/{len(a['fin'])}  着手/レース {np.mean(a['cm']):.0f}  "
                f"禁止帯 {np.mean(a['ban']):.1f}秒")
        print(line)
    if base and base["inc"]:
        b = np.mean(base["inc"]); bc = np.mean(base["cm"])
        print()
        for lab, a in arms.items():
            if lab == "base" or not a["inc"]:
                continue
            d = np.mean(a["inc"]) - b
            dc = 100 * (np.mean(a["cm"]) - bc) / max(bc, 1e-9)
            ok = "✅線を満たす" if d <= -1.0 else "→ 線に届かない"
            print(f"{lab}: 事象/車 {d:+.2f}（線は −1.0）{ok}   着手 {dc:+.0f}%"
                  + ("  ⚠️着手が15%超減っている" if dc < -15 else ""))
        print("\n⚠️ s90-120 の壁の半減は wall_where3.py で別に見ること（測位が要る）。")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "output/ban_abba.manifest")
