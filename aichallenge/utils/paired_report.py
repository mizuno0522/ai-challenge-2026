#!/usr/bin/env python3
"""A/B をペア内差分で判定する。

【なぜ作ったか・2026-08-17】
`night_report.py` は Mann-Whitney（**プール比較**）で判定していた。しかし A/A
（処置なしで両アームを同一設定にした帰無実験）で

    プール比較   p = **0.053**   ← 処置が無いのに有意すれち
    ペア内差分   p = 0.302

が出ている。走行は時間とともにドリフトする（マシンの状態・相手の挙動）ので、
**プールすると隣接した走行どうしの相関が「差」に見える**。
ペア内差分は 2026-08-14 に事前登録済みだったのに、実際には使われていなかった。

使い方:

    python3 aichallenge/utils/paired_report.py output/xxx.manifest

⚠️ ペアは manifest の**連続する2行**。night_ab.sh は A→B / B→A を交互に出すので、
   偶数行から2行ずつ取れば1ペアになる。どちらかが `valid=NO` ならペアごと落とす
   （片方だけ落とすとペアが壊れる）。
"""
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def wilcoxon(d):
    """符号付き順位検定の両側 p（正規近似）。d は差分の列。"""
    d = [x for x in d if x != 0]
    n = len(d)
    if n < 6:
        return float("nan"), n
    order = sorted(range(n), key=lambda i: abs(d[i]))
    ranks = [0.0] * n
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(d[order[j + 1]]) == abs(d[order[i]]):
            j += 1
        avg = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = avg
        i = j + 1
    wp = sum(r for r, x in zip(ranks, d) if x > 0)
    mu = n * (n + 1) / 4.0
    sd = math.sqrt(n * (n + 1) * (2 * n + 1) / 24.0)
    if sd == 0:
        return float("nan"), n
    z = (wp - mu) / sd
    p = math.erfc(abs(z) / math.sqrt(2.0))
    return p, n


def read_manifest(path):
    rows = []
    for ln in open(path):
        if ln.startswith("#") or not ln.strip():
            continue
        f = ln.rstrip("\n").split("\t")
        if len(f) < 7:
            continue
        # ⚠️ night_ab.sh は pen_sec と pen_n を**空白**区切りで1フィールドに書いている
        #    ので、ヘッダの9列に対して実データは8列しかない。列番号で valid を取ると
        #    ずれる（実際にずれて「有効0ペア」と出た）。値で探す。
        valid = "YES" if any(x.strip() == "YES" for x in f) else "NO"
        rows.append({"arm": f[0].strip(), "run": f[1].strip(),
                     "laps": f[4] if len(f) > 4 else "", "valid": valid})
    return rows


def metrics(run):
    """1走行ぶんの指標。ログが無ければ None。"""
    d = os.path.join("output", run)
    log = os.path.join(d, "d1/autoware.log")
    if not os.path.exists(log):
        return None
    out = {}
    try:
        from rearend_report import bt_counts
        c = bt_counts(d)
        if c:
            for k in ("commit", "commit_fast", "decline_tick", "sep_short_tick",
                      "interrupt", "laps", "race_sec", "sec_per_lap"):
                if k in c:
                    out[k] = c[k]
            # 操作チェック用。事前登録どおり [寄り切り距離不足] が B で減ること。
            txt = open(log, errors="ignore").read()
            out["room_short_tick"] = txt.count("[寄り切り距離不足]")
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ bt_counts 失敗 {run}: {e}")
    try:
        from approach_report import summarize
        s = summarize(log)
        if s:
            out["stopped_frac"] = s["stopped_frac"]
            out["n_ep"] = s["n_ep"]
            out["min_gap_med"] = s["min_gap_med"]
            out["brake_onset_gap_med"] = s["brake_onset_gap_med"]
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ summarize 失敗 {run}: {e}")
    return out


LABELS = [
    ("room_short_tick", "★操作チェック [寄り切り距離不足]", True),
    ("commit", "★着手回数", False),
    ("commit_fast", "★4m/s以上での着手", False),
    ("stopped_frac", "★接近中に止まった率", True),
    ("sec_per_lap", "★1周あたり秒", True),
    ("race_sec", "総秒数", True),
    ("laps", "周回数", False),
    ("interrupt", "追い越しの中断", True),
    ("decline_tick", "見送り(全体)", True),
    ("min_gap_med", "最接近[m]", False),
    ("brake_onset_gap_med", "制動開始の車間[m]", False),
    ("n_ep", "接近回数", False),
]


def main(man):
    rows = read_manifest(man)
    pairs = []
    for i in range(0, len(rows) - 1, 2):
        a, b = rows[i], rows[i + 1]
        if a["arm"] == b["arm"]:
            print(f"  ⚠️ 同じアームが連続 ({a['run']}, {b['run']})。交互になっていない")
            continue
        if a["valid"] != "YES" or b["valid"] != "YES":
            continue
        pairs.append((a, b) if a["arm"] == "A" else (b, a))
    print(f"=== ペア内差分  有効 {len(pairs)}ペア / manifest {len(rows)}走行 ===\n")
    if not pairs:
        print("  有効なペアが無い")
        return
    data = []
    for a, b in pairs:
        ma, mb = metrics(a["run"]), metrics(b["run"])
        if ma and mb:
            data.append((ma, mb))
    print(f"  ログを読めたペア {len(data)}\n")
    print(f"  {'指標':>26s} {'A中央':>8s} {'B中央':>8s} {'差の中央':>9s} {'両側p':>7s}")
    for key, lab, lower_better in LABELS:
        d = [(mb[key] - ma[key]) for ma, mb in data
             if key in ma and key in mb
             and ma[key] == ma[key] and mb[key] == mb[key]]
        if len(d) < 3:
            continue
        va = [ma[key] for ma, mb in data if key in ma and ma[key] == ma[key]]
        vb = [mb[key] for ma, mb in data if key in mb and mb[key] == mb[key]]
        p, n = wilcoxon(d)
        mark = ""
        if p == p and p < 0.05:
            good = (statistics.median(d) < 0) == lower_better
            mark = "  ★有意(良)" if good else "  ⚠️有意(悪)"
        print(f"  {lab:>26s} {statistics.median(va):8.2f} {statistics.median(vb):8.2f} "
              f"{statistics.median(d):+9.2f} {p:7.3f}{mark}")
    print("\n  ⚠️ 判定は事前登録の順で行う。操作チェックが動いていなければ、"
          "主指標の差は変更の効果ではない。")
    print("  ⚠️ n を増やして消えるものは効果ではない（前例2件）。逐次的に覗いて止めない。")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
