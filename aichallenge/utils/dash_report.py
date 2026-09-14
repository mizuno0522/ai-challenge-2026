"""発進帯の絶対量をスロット別に測る（§129.4-D の判定計器・09-14）。
launch_report.py は s=100 m 到達（交通が混ざる）だったので、発進の 20 m だけを切り出す版。
  ① 発進（v>0.5 の最初）から**走行 20 m** までの秒 ② 発進 20 秒内の罰を kind 別（wall / crash）
  ③ ブースト 1 発目の t-t0 ④ 総秒・>480
判定はスロット別に読む（合算で見ると d1 の害が消える・09-14 の教訓）。
使い方: python3 dash_report.py output/duel4_rg32.manifest base,baser,flg,flgr [20]
"""
import json, os, re, statistics as st, sys, collections
from math import comb, hypot
S = "/home/mizuno/aichallenge-racingkart"
TS = re.compile(r"\[(\d{10}\.\d+)\]")
EGO = re.compile(r"🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=[-+\d.]+ v=([-+\d.]+)")
BOOST = re.compile(r"Boost triggered at s=(\d+)m.*v=([\d.]+)m/s")
GRID = re.compile(r"🏁 グリッド位置 P(\d)")
BLOCKED = re.compile(r"🚀 発進窓: grid 上限の迂回を封鎖")


def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)


def car(run, d, dist_m):
    log = f"{S}/output/{run}/{d}/autoware.log"; det = f"{S}/output/{run}/{d}-result-details.json"
    if not (os.path.exists(log) and os.path.exists(det)): return None
    t0 = None; tD = None; trav = 0.0; last = None; fire = None; grid = None; blocked = 0
    for line in open(log, errors="ignore"):
        m = TS.search(line)
        if not m: continue
        t = float(m.group(1))
        g = GRID.search(line)
        if g and grid is None: grid = int(g.group(1))
        if BLOCKED.search(line): blocked += 1
        e = EGO.search(line)
        if e:
            x, y, v = float(e.group(1)), float(e.group(2)), float(e.group(3))
            if t0 is None and v > 0.5: t0 = t; last = (x, y)
            elif t0 is not None and tD is None:
                dd = hypot(x - last[0], y - last[1])
                if dd < 5.0: trav += dd          # 位置飛びは無視（duel4 の他所と同じ規約）
                last = (x, y)
                if trav >= dist_m: tD = t - t0
        b = BOOST.search(line)
        if b and fire is None: fire = t
    j = json.load(open(det)); ev = j.get("penalty_events") or []
    early = collections.Counter(x.get("kind") for x in ev if x.get("race_time", 1e9) <= 20.0)
    return dict(grid=grid, tD=tD, wall=early.get("wall", 0), crash=early.get("crash", 0),
                boost=(round(fire - t0, 1) if (fire and t0) else None), blocked=blocked,
                tot=j.get("total_lap_time"), fin=j.get("finished"), pen=j.get("penalty_count"))


def main(man, arms, dist_m):
    races = []
    for line in open(man):
        f = line.rstrip("\n").split("\t")
        if len(f) < 7: continue
        run = f[1]; am = {c.split("=")[0]: c.split("=")[1] for c in f[2:6]}
        hz = [float(x) for x in f[6].replace("hz=", "").split() if x not in ("?", "")]
        if hz and min(hz) < 29.5: continue
        r = {}
        for d, a in am.items():
            c = car(run, d, dist_m)
            if c: r[(a, d)] = c
        if r: races.append(r)
    print(f"レース {len(races)}（Hz<29.5 除外後）・到達距離 {dist_m:.0f} m")
    print(f"{'腕':6s}{'slot':5s}{'n':>3s} {'grid':>5s} {f'{dist_m:.0f}m到達 中央':>13s} {'発進20s wall':>12s} {'同 crash':>9s} "
          f"{'ブースト1発目':>13s} {'封鎖行':>6s} {'総秒中央':>9s} {'>480':>5s}")
    cell = collections.defaultdict(list)
    for r in races:
        for k, v in r.items(): cell[k].append(v)
    for k in sorted(cell):
        v = cell[k]; n = len(v); tD = [x["tD"] for x in v if x["tD"] is not None]
        bo = [x["boost"] for x in v if x["boost"] is not None]
        grids = {x["grid"] for x in v}
        print(f"{k[0]:6s}{k[1]:5s}{n:3d} {str(sorted(g for g in grids if g)):>5s} "
              f"{(st.median(tD) if tD else float('nan')):13.2f} "
              f"{sum(x['wall'] for x in v):6d}/{n:<5d} {sum(x['crash'] for x in v):4d}/{n:<4d} "
              f"{(st.median(bo) if bo else float('nan')):13.1f} {sum(x['blocked'] for x in v):6d} "
              f"{st.median(x['tot'] for x in v):9.1f} {sum(1 for x in v if (x['tot'] or 0) > 480 or not x['fin']):5d}")
    # スロット別に読む。⚠️ ラテン方格なので**同一レース内の同一スロットに 2 腕は居ない**
    # ＝対の差は取れない。既定ペア(base,baser)と処置ペア(flg,flgr)をスロットごとに束ね、
    # **帰無ペアの差（base−baser / flg−flgr）を雑音床**として並べて読む（09-14 §129.4-D）。
    A0, A1, B0, B1 = arms
    def pool(names, d, key):
        return [x[key] for a in names for x in cell.get((a, d), []) if x[key] is not None]
    print(f"\n{'slot':5s}{dist_m:.0f}m到達: 既定中央 / 処置中央 / 差   ｜ 帰無の差(既定ペア, 処置ペア)")
    for d in ("d1", "d2", "d3", "d4"):
        ba, tr = pool((A0, A1), d, "tD"), pool((B0, B1), d, "tD")
        if not (ba and tr): continue
        n0, n1 = pool((A0,), d, "tD"), pool((A1,), d, "tD")
        m0, m1 = pool((B0,), d, "tD"), pool((B1,), d, "tD")
        null_a = (st.median(n1) - st.median(n0)) if (n0 and n1) else float("nan")
        null_b = (st.median(m1) - st.median(m0)) if (m0 and m1) else float("nan")
        print(f"  {d}  {st.median(ba):6.2f} / {st.median(tr):6.2f} / {st.median(tr)-st.median(ba):+6.2f} s "
              f"  ｜ {null_a:+.2f}, {null_b:+.2f}   (n 既定{len(ba)} 処置{len(tr)})")
    print(f"\n{'slot':5s}総秒: 既定中央 / 処置中央 / 差   ｜ 帰無の差")
    for d in ("d1", "d2", "d3", "d4"):
        ba, tr = pool((A0, A1), d, "tot"), pool((B0, B1), d, "tot")
        if not (ba and tr): continue
        n0, n1 = pool((A0,), d, "tot"), pool((A1,), d, "tot")
        m0, m1 = pool((B0,), d, "tot"), pool((B1,), d, "tot")
        print(f"  {d}  {st.median(ba):6.1f} / {st.median(tr):6.1f} / {st.median(tr)-st.median(ba):+6.1f} s "
              f"  ｜ {(st.median(n1)-st.median(n0)):+.1f}, {(st.median(m1)-st.median(m0)):+.1f}")

    def fisher(a, b, c, d):
        """2x2 の片側+両側（処置の wall 件数 a/(a+b) 対 既定 c/(c+d)）。台数が分母。"""
        n = a + b + c + d
        def pr(x):
            return comb(a + b, x) * comb(c + d, a + c - x) / comb(n, a + c)
        lo = max(0, a + c - (c + d)); hi = min(a + b, a + c)
        p0 = pr(a)
        return sum(pr(x) for x in range(lo, hi + 1) if pr(x) <= p0 * (1 + 1e-9))

    print("\n発進 20 秒内 wall（主害の線: 処置 ≥ 既定の 2 倍 かつ p<0.05 → 不採用）")
    for d in ("d1", "d2", "d3", "d4"):
        tr = [x for a in (B0, B1) for x in cell.get((a, d), [])]
        ba = [x for a in (A0, A1) for x in cell.get((a, d), [])]
        if not (tr and ba): continue
        wt, wb = sum(x["wall"] for x in tr), sum(x["wall"] for x in ba)
        rt, rb = wt / len(tr), wb / len(ba)
        p = fisher(wt, len(tr) - wt, wb, len(ba) - wb) if (wt + wb) else 1.0
        ratio = (rt / rb) if rb else (float("inf") if rt else 1.0)
        print(f"  {d}: 処置 {wt}/{len(tr)} = {rt:.3f}/台   既定 {wb}/{len(ba)} = {rb:.3f}/台   "
              f"比 {ratio:.1f}  p={p:.4f}")
    print("\n発進 20 秒内 crash")
    for d in ("d1", "d2", "d3", "d4"):
        tr = [x for a in (B0, B1) for x in cell.get((a, d), [])]
        ba = [x for a in (A0, A1) for x in cell.get((a, d), [])]
        if not (tr and ba): continue
        print(f"  {d}: 処置 {sum(x['crash'] for x in tr)}/{len(tr)}   既定 {sum(x['crash'] for x in ba)}/{len(ba)}")
    print("\n罰回数/台・>480（代償の線）")
    for lab, names in (("既定", (A0, A1)), ("処置", (B0, B1))):
        v = [x for a in names for d in ("d1", "d2", "d3", "d4") for x in cell.get((a, d), [])]
        print(f"  {lab}: 罰 {st.mean(x['pen'] for x in v):.2f}/台 (n={len(v)})  "
              f">480/未完走 {sum(1 for x in v if (x['tot'] or 0) > 480 or not x['fin'])}  "
              f"総秒 p99 {sorted(x['tot'] for x in v)[int(0.99*len(v))-1]:.1f}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2].split(","), float(sys.argv[3]) if len(sys.argv) > 3 else 20.0)
