"""タイムアウトした本の到達点を、決勝の順位規則（完走順 →「周回数＋セクション数」→ 罰回数）で読む（09-15・§125.4 の残件）。

我々はこれまで「420 秒超／480 秒超」を**二値**で数えてきたが、原典は
「完走する前にタイムアウトになった場合は**周回数＋セクション数**が多いほど上位」。
間に合わなかった本でも**どこまで進んだか**で順位が付くので、未完走の本を 0 点として扱うのは誤り。

⚠️ AWSIM の「セクション」の定義は原典に数も境界も無く、結果 JSON にも列が無い（`lap_count` まで）。
   ここでは**参照線の弧長 s を等分した仮想セクション**（既定 12 分割・1 周 344 m ≒ 28.7 m/section）で代用する。
   ⇒ **順位の絶対値ではなく「腕どうしの到達点の比較」にだけ使う**。セクション数が判明したら `--sections` を合わせる。

使い方: python3 timeout_rank.py output/duel4_rg32.manifest [分割数=12]
出力: 未完走の本の一覧（腕・slot・周回・セクション・到達 s・総秒）と、腕別の「未完走時の平均到達セクション」。
"""
import json, os, re, sys, collections, statistics as st
import numpy as np

S = "/home/mizuno/aichallenge-racingkart"
ENV = f"{S}/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_t48.csv"
_l = np.loadtxt(ENV, delimiter=",", skiprows=1)
_S, _X, _Y = _l[:, 0], _l[:, 1], _l[:, 2]
LAP_M = float(_S[-1])
EGO = re.compile(r"🏁ego xy=\(([-\d.]+),([-\d.]+)\)")


def last_s(run, d):
    """最後に観測した自車位置の弧長 s[m]。ログが無ければ None。"""
    log = f"{S}/output/{run}/{d}/autoware.log"
    if not os.path.exists(log):
        return None
    xy = None
    for line in open(log, errors="ignore"):
        m = EGO.search(line)
        if m:
            xy = (float(m.group(1)), float(m.group(2)))
    if xy is None:
        return None
    i = int(np.argmin((_X - xy[0]) ** 2 + (_Y - xy[1]) ** 2))
    return float(_S[i])


def main(man, sections=12):
    seg = LAP_M / sections
    rows = []
    by_arm = collections.defaultdict(list)
    for line in open(man):
        f = line.rstrip("\n").split("\t")
        if len(f) < 7:
            continue
        run = f[1]
        arms = {c.split("=")[0]: c.split("=")[1] for c in f[2:6]}
        hz = [float(x) for x in f[6].replace("hz=", "").split() if x not in ("?", "")]
        if hz and min(hz) < 29.5:
            continue
        for d, a in arms.items():
            det = f"{S}/output/{run}/{d}-result-details.json"
            if not os.path.exists(det):
                continue
            j = json.load(open(det))
            fin = bool(j.get("finished"))
            lap = j.get("lap_count") or 0
            tot = j.get("total_lap_time")
            s = last_s(run, d)
            sec = int(s // seg) if (s is not None and not fin) else None
            by_arm[a].append(dict(fin=fin, lap=lap, sec=sec, tot=tot))
            if not fin:
                rows.append((a, d, run, lap, sec, s, tot, j.get("penalty_count")))
    print(f"1 周 {LAP_M:.1f} m を {sections} 分割（1 section = {seg:.1f} m）")
    if rows:
        print(f"\n未完走 {len(rows)} 台（周回＋セクションが多いほど上位）")
        print(f"{'腕':6s}{'slot':5s}{'run':17s}{'周':>3s}{'sec':>5s}{'到達s':>8s}{'総秒':>8s}{'罰':>4s}")
        for r in sorted(rows, key=lambda r: (-(r[3]), -(r[4] or 0))):
            print(f"{r[0]:6s}{r[1]:5s}{r[2]:17s}{r[3]:3d}{(r[4] if r[4] is not None else -1):5d}"
                  f"{(r[5] or float('nan')):8.1f}{(r[6] or float('nan')):8.1f}{(r[7] or 0):4d}")
    else:
        print("\n未完走 0 台（この土俵ではセクション順位は発生しない）")
    print(f"\n{'腕':6s}{'n':>4s}{'完走':>6s}{'未完走':>7s}{'未完走時の平均 周+sec':>22s}")
    for a in sorted(by_arm):
        v = by_arm[a]
        un = [x for x in v if not x["fin"]]
        sc = [x["lap"] + (x["sec"] or 0) / sections for x in un if x["sec"] is not None]
        print(f"{a:6s}{len(v):4d}{sum(1 for x in v if x['fin']):6d}{len(un):7d}"
              f"{(st.mean(sc) if sc else float('nan')):22.2f}")


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 12)
