"""4 台デュエルの集計。使い方: duel4_report.py [manifest] [--merge]

判定順（[[outcome_first_then_mechanism]]・09-01 に公式ルールで確定）:
  ① **完走順**（各試合の上位 2 チームが実機決勝へ進む＝2 位以内に入るか）
  ② **生の罰回数**（SIM 決勝の順位は「ペナルティ回数が少ないほど上位」。AWSIM が自動検出する
     追突 `crash` / 壁衝突 `wall` / 入力異常 `over` を**畳まずに**数えた件数）
  ③ 秒差（対の比較）→ ④ 発火・機構の指標

⚠️ 罰は **2 通りに数える**。生の件数＝本番の順位が付く数え方。30 秒で畳んだ「事象」＝機構を診断する
   ための数え方（1 回の楔が 12 件に膨らむため）。両方を並べて出す。
⚠️ 本番の走行窓は **8 分＝480 秒**（ローカルの `session_timeout` は 600 秒で甘い）。
   480 秒超は「遅い本」ではなく **完走不能**として数える。
⚠️ 30 Hz 未満の車が居る本は比較から除外する。

`--merge` は末尾 `r` の腕（`T15r` など・ラテン方格を保つための複製）を元の名前に畳む。
"""
import json, sys, glob, statistics as st, collections, itertools

S = "/home/mizuno/aichallenge-racingkart"
args = [a for a in sys.argv[1:] if not a.startswith("--")]
MERGE = "--merge" in sys.argv[1:]
mf = args[0] if args else f"{S}/output/duel4.manifest"

RACE_WINDOW = 480.0   # 本番の走行時間（8 分）
BLOWUP = 380.0        # 従来の「崩れ」判定線（参考）


import os, re, numpy as _np
_ENV = f"{S}/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_t48.csv"
_L = _np.loadtxt(_ENV, delimiter=",", skiprows=1); _TS, _TX, _TY = _L[:, 0], _L[:, 1], _L[:, 2]; TRACK_LEN = float(_TS[-1])
_EGO = re.compile(r"🏁ego xy=\(([-\d.]+),([-\d.]+)\)")
def progress(run, slot, laps, finished):
    """未完走の車の進捗＝周回数＋周内距離/周長（★09-12 原典: タイムアウト時は「周回数＋セクション数」で順位）。
    完走なら required_laps。周内距離は autoware.log の最後の 🏁ego xy を参照線へ射影して出す（セクション数の代理）。"""
    if finished:
        return float(laps)
    log = f"{S}/output/{run}/d{slot}/autoware.log"
    if not os.path.exists(log):
        return float(laps)
    m = _EGO.findall(open(log, errors="ignore").read())
    if not m:
        return float(laps)
    x, y = float(m[-1][0]), float(m[-1][1])
    s = float(_TS[int(_np.argmin((_TX - x) ** 2 + (_TY - y) ** 2))])
    return laps + s / TRACK_LEN
def events(ev, kind, window=30.0):
    """同じ種類の罰を 30 秒で畳んで「事象」にする（診断用）。"""
    t = sorted(e.get("race_time", 0.0) for e in ev if e.get("kind") == kind)
    n = 0; last = -1e9
    for x in t:
        if x - last > window:
            n += 1
        last = x
    return n


def first_gap(ev):
    """1 回目の壁接触から 2 回目までの間隔（罰＝速度制限の連鎖が切れたか）。"""
    t = sorted(e.get("race_time", 0.0) for e in ev if e.get("kind") == "wall")
    return t[1] - t[0] if len(t) >= 2 else None


rows = []
dropped = []
for ln in open(mf):
    p = ln.rstrip("\n").split("\t")
    if len(p) < 6:
        continue
    run = p[1]
    slots = {}
    for cell in p[2:6]:
        d, v = cell.split("=")
        if MERGE and v.endswith("r"):
            v = v[:-1]
        slots[int(d[1])] = v
    hz = [float(x) if x not in ("?", "") else 0.0 for x in p[6].replace("hz=", "").split()]
    res = []
    for slot in (1, 2, 3, 4):
        f = glob.glob(f"{S}/output/{run}/d{slot}-result-details.json")
        if not f:
            continue
        j = json.load(open(f[0]))
        ev = j.get("penalty_events", [])
        bk = j.get("penalty_by_kind", {})
        res.append(dict(
            ver=slots[slot], slot=slot,
            laps=j.get("lap_count", 0), total=j.get("total_lap_time", 0.0),
            finished=bool(j.get("finished")),
            prog=progress(run, slot, j.get("lap_count", 0), bool(j.get("finished"))),
            praw=j.get("penalty_count", 0),
            psec=j.get("penalty_total_seconds", 0.0),
            wall_raw=bk.get("wall", {}).get("count", 0),
            crash_raw=bk.get("crash", {}).get("count", 0),
            over_raw=bk.get("over", {}).get("count", 0),
            wall_ev=events(ev, "wall"), crash_ev=events(ev, "crash"),
            lap1_raw=sum(1 for e in ev if e.get("kind") == "wall" and e.get("lap") == 1),
            lap1_sec=sum(e.get("duration", 0.0) for e in ev
                         if e.get("kind") == "wall" and e.get("lap") == 1),
            lap1_ev=events([e for e in ev if e.get("lap") == 1], "wall"),
            gap12=first_gap(ev),
        ))
    if len(res) < 4:
        dropped.append((run, "結果ファイル不足")); continue
    if hz and min(hz) < 29.0:
        dropped.append((run, f"周期 {min(hz):.1f}Hz")); continue
    # 完走は総秒順、未完走は進捗（周＋周内距離）順＝原典のタイムアウト規則（周回数＋セクション数）に合わせる
    res.sort(key=lambda r: (0 if r["finished"] else 1, r["total"] if r["finished"] else -r["prog"]))
    for pos, r in enumerate(res, 1):
        r["run"] = run; r["pos"] = pos; r["hz"] = min(hz) if hz else 0
        rows.append(r)

vers = sorted({r["ver"] for r in rows},
              key=lambda v: st.mean([x["pos"] for x in rows if x["ver"] == v]))
n_race = len({r["run"] for r in rows})
print(f"== 4 台デュエル {n_race} レース（除外 {len(dropped)} 本）"
      + ("  ※末尾 r の腕を畳んだ" if MERGE else ""))
if dropped:
    for d in dropped:
        print(f"   除外: {d[0]} {d[1]}")

# ---- ① 完走順（本番は各試合の上位 2 チームが進出） ----
print("\n① 完走順 — 各試合の上位 2 に入るか")
print(f"{'版':7}{'平均順位':>8}{'2位以内':>9}{'1位':>5}{'2位':>4}{'3位':>4}{'4位':>4}"
      f"{'本数':>6}")
for v in vers:
    r = [x for x in rows if x["ver"] == v]
    c = collections.Counter(x["pos"] for x in r)
    top2 = sum(1 for x in r if x["pos"] <= 2)
    print(f"{v:7}{st.mean([x['pos'] for x in r]):8.2f}"
          f"{f'{top2}/{len(r)}':>9}{c[1]:5d}{c[2]:4d}{c[3]:4d}{c[4]:4d}{len(r):6d}")

# ---- ② 生の罰回数（SIM 決勝の順位はこれ） ----
print("\n② 生の罰回数 — SIM 決勝の順位はこれで付く（畳まない件数）")
print(f"{'版':7}{'中央':>6}{'p90':>6}{'最大':>6}{'0件':>7}"
      f"{'壁':>7}{'追突':>6}{'入力異常':>9}{'罰秒中央':>10}")
for v in vers:
    r = [x for x in rows if x["ver"] == v]
    pr = sorted(x["praw"] for x in r)
    p90 = pr[min(len(pr) - 1, int(len(pr) * 0.9))]
    print(f"{v:7}{st.median(pr):6.1f}{p90:6d}{pr[-1]:6d}"
          f"{f'{sum(1 for x in pr if x == 0)}/{len(pr)}':>7}"
          f"{sum(x['wall_raw'] for x in r):7d}{sum(x['crash_raw'] for x in r):6d}"
          f"{sum(x['over_raw'] for x in r):9d}"
          f"{st.median([x['psec'] for x in r]):10.1f}")

# ---- ③ 秒と完走可否 ----
print(f"\n③ 秒 — 本番の窓は {RACE_WINDOW:.0f} 秒（8 分）。超過＝完走不能")
print(f"{'版':7}{'総秒中央':>9}{'最良':>8}{'最悪':>8}{'>480秒':>9}{'>380秒':>9}{'未完走':>7}{'進捗(周)':>9}")
for v in vers:
    r = [x for x in rows if x["ver"] == v]
    tot = sorted(x["total"] for x in r)
    over = sum(1 for t in tot if t > RACE_WINDOW)
    blow = sum(1 for t in tot if t > BLOWUP)
    dnf = [x["prog"] for x in r if not x["finished"]]
    print(f"{v:7}{st.median(tot):9.1f}{tot[0]:8.1f}{tot[-1]:8.1f}"
          f"{f'{over}/{len(tot)}':>9}{f'{blow}/{len(tot)}':>9}{len(dnf):7d}"
          f"{(f'{st.mean(dnf):.2f}' if dnf else '—'):>9}")

# ---- ④ 機構の指標（診断用・主指標にしない） ----
print("\n④ 機構の指標（診断用・畳んだ事象／lap1／罰の連鎖）")
print(f"{'版':7}{'壁事象':>8}{'接触事象':>9}{'lap1壁(生)':>12}{'lap1壁秒':>10}"
      f"{'lap1事象':>10}{'1→2回目の間隔':>15}")
for v in vers:
    r = [x for x in rows if x["ver"] == v]
    gaps = [x["gap12"] for x in r if x["gap12"] is not None]
    g = f"{st.median(gaps):.1f}s(n={len(gaps)})" if gaps else "—"
    print(f"{v:7}{sum(x['wall_ev'] for x in r):8d}{sum(x['crash_ev'] for x in r):9d}"
          f"{sum(x['lap1_raw'] for x in r):12d}{sum(x['lap1_sec'] for x in r):10.1f}"
          f"{sum(x['lap1_ev'] for x in r):10d}{g:>15}")

# ---- 位置の効果 ----
print("\n位置の効果（版に関係なくスロット別の平均順位）")
for slot in (1, 2, 3, 4):
    r = [x for x in rows if x["slot"] == slot]
    if r:
        print(f"   P{slot}: 平均順位 {st.mean([x['pos'] for x in r]):.2f}"
              f"  総秒中央 {st.median([x['total'] for x in r]):.1f}"
              f"  lap1 壁(生) {sum(x['lap1_raw'] for x in r):3d}  (n={len(r)})")

# ---- 対の比較（同じレース内） ----
if len(vers) > 1:
    print("\n対の比較（同じレース内・行が列より速いと負の値／罰回数の差）")
    print(f"{'':7}" + "".join(f"{v:>14}" for v in vers))
    for a in vers:
        line = f"{a:7}"
        for b in vers:
            if a == b:
                line += f"{'—':>14}"; continue
            ds, dp = [], []
            for run in {r["run"] for r in rows}:
                ra = [x for x in rows if x["run"] == run and x["ver"] == a]
                rb = [x for x in rows if x["run"] == run and x["ver"] == b]
                for xa, xb in itertools.product(ra, rb):
                    ds.append(xa["total"] - xb["total"])
                    dp.append(xa["praw"] - xb["praw"])
            line += f"{st.median(ds):>+8.1f}/{st.median(dp):>+5.1f}" if ds else f"{'-':>14}"
        print(line)
    print("   （セルは「秒差 / 罰回数差」。どちらも負なら行の版が有利）")
