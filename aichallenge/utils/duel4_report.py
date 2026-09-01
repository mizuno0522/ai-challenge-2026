"""4 台デュエルの集計。使い方: duel4_report.py [manifest]

出す順（判定の順番・[[outcome_first_then_mechanism]]）:
  ① 順位（決勝は順位で決まる）→ ② 秒（対の比較）→ ③ 崩れ率と壁/接触の事象 → ④ 位置の効果
⚠️ 罰は「件数」でなく **30 秒で畳んだ事象**で数える（1 回の楔が 12 件に膨らむため）。
⚠️ 30 Hz 未満の車が居る本は比較から除外する。
"""
import json, sys, glob, statistics as st, collections

S = "/home/mizuno/aichallenge-racingkart"
mf = sys.argv[1] if len(sys.argv) > 1 else f"{S}/output/duel4.manifest"


def events(ev, kind, window=30.0):
    """同じ種類の罰を 30 秒で畳んで「事象」にする。"""
    t = sorted(e.get("race_time", 0.0) for e in ev if e.get("kind") == kind)
    n = 0; last = -1e9
    for x in t:
        if x - last > window:
            n += 1
        last = x
    return n


rows = []          # (run, version, slot, laps, total, wall_n, crash_n, pos, hz)
dropped = []
for ln in open(mf):
    p = ln.rstrip("\n").split("\t")
    if len(p) < 6:
        continue
    run = p[1]
    slots = {}
    for cell in p[2:6]:
        d, v = cell.split("=")
        slots[int(d[1])] = v
    hz = [float(x) if x not in ("?", "") else 0.0 for x in p[6].replace("hz=", "").split()]
    res = []
    for slot in (1, 2, 3, 4):
        f = glob.glob(f"{S}/output/{run}/d{slot}-result-details.json")
        if not f:
            continue
        j = json.load(open(f[0]))
        ev = j.get("penalty_events", [])
        res.append([slots[slot], slot, j.get("lap_count", 0), j.get("total_lap_time", 0.0),
                    events(ev, "wall"), events(ev, "crash")])
    if len(res) < 4:
        dropped.append((run, "結果ファイル不足")); continue
    if hz and min(hz) < 29.0:
        dropped.append((run, f"周期 {min(hz):.1f}Hz")); continue
    res.sort(key=lambda r: (-r[2], r[3]))
    for pos, r in enumerate(res, 1):
        rows.append((run, r[0], r[1], r[2], r[3], r[4], r[5], pos, min(hz) if hz else 0))

vers = sorted({r[1] for r in rows}, key=lambda v: st.mean([x[7] for x in rows if x[1] == v]))
n_race = len({r[0] for r in rows})
print(f"== 4 台デュエル {n_race} レース（除外 {len(dropped)} 本）")
if dropped:
    for d in dropped: print(f"   除外: {d[0]} {d[1]}")
print(f"\n{'版':6}{'平均順位':>8}{'1位':>5}{'2位':>4}{'3位':>4}{'4位':>4}"
      f"{'総秒中央':>9}{'最良':>8}{'最悪':>8}{'崩れ率':>8}{'壁事象':>8}{'接触事象':>9}")
for v in vers:
    r = [x for x in rows if x[1] == v]
    tot = sorted(x[4] for x in r)
    c = collections.Counter(x[7] for x in r)
    blow = sum(1 for x in r if x[4] > 380)
    print(f"{v:6}{st.mean([x[7] for x in r]):8.2f}{c[1]:5d}{c[2]:4d}{c[3]:4d}{c[4]:4d}"
          f"{st.median(tot):9.1f}{tot[0]:8.1f}{tot[-1]:8.1f}"
          f"{blow}/{len(r):<6}{sum(x[5] for x in r):8d}{sum(x[6] for x in r):9d}")

print("\n位置の効果（版に関係なくスロット別の平均順位）")
for slot in (1, 2, 3, 4):
    r = [x for x in rows if x[2] == slot]
    if r:
        print(f"   P{slot}: 平均順位 {st.mean([x[7] for x in r]):.2f}  総秒中央 {st.median([x[4] for x in r]):.1f}  (n={len(r)})")

if len(vers) > 1:
    print("\n対の比較（同じレース内の秒差・行が列より速いと負の値）")
    print(f"{'':6}" + "".join(f"{v:>9}" for v in vers))
    for a in vers:
        line = f"{a:6}"
        for b in vers:
            if a == b:
                line += f"{'—':>9}"; continue
            d = []
            for run in {r[0] for r in rows}:
                ra = [x for x in rows if x[0] == run and x[1] == a]
                rb = [x for x in rows if x[0] == run and x[1] == b]
                if ra and rb:
                    d.append(ra[0][4] - rb[0][4])
            line += f"{st.median(d):>+9.1f}" if d else f"{'-':>9}"
        print(line)
