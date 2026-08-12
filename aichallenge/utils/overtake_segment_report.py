#!/usr/bin/env python3
"""**BT が追い越しモードに切り替えていた区間だけ**を評価する。

なぜ要るのか
------------
構成の前提は「通常走行は MPC / 復帰はルールベースの独自ノード / MPPI は追い越しの
ときだけ」。したがって MPPI を評価するなら、**MPPI に権限が渡っていた区間**だけを
見なければならない。

- レース単位（周回・総秒）… 先頭ハンディと相手の自滅に支配される
  （[[leader_is_speed_handicapped]] [[race53_win_does_not_validate]]）
- 遭遇単位（`encounter_report.py`）… 相手に 15m 以内へ近づいた瞬間から数えるので、
  **MPC が普通に追走しているだけの時間**が大量に混ざる。実測の稼働率は
  追越 2.1〜8.3% しかない（`mppi_controller` の `[追越/緊急/余韻]`）。

ここでは bt_navigator が毎tick出している `📤 出力: 出所=...` を窓に使う。
これは **BT がどの枝の出力を採用したか**そのもので、両アームで出る
（bt_navigator は USE_MPPI に関係なく動く）。`/control/mppi_engaged` は
base 側に存在しないので窓にできない — それだと base の窓が空になり比較にならない。

同じ行に `実車速` と `blocking_gap`（前を塞いでいる車までの距離、-1.00 は該当なし）
が載っているので、区間中の速度と車間の詰まり方がそのまま取れる。

⚠️ ログの出力は約 1.7Hz（0.6秒間隔）。秒単位の議論には十分だが、
   これより細かい現象（1tickの跳ね）はここでは見えない。

使い方:
    python3 aichallenge/utils/overtake_segment_report.py output/20260812-204643
    python3 aichallenge/utils/overtake_segment_report.py --ab \\
        base output/A1 output/A2 vs mppi output/B1 output/B2
"""
import argparse
import glob
import os
import re
import statistics
import sys

LINE = re.compile(
    r"\[(?P<t>1[0-9]{9}\.[0-9]+)\].*?📤 出力: 出所=(?P<src>\S+?)\s"
    r".*?実車速=(?P<v>-?[0-9.]+)m/s\s+blocking_gap=(?P<gap>-?[0-9.]+)")

OVERTAKE = "🔄Overtake"
BRIDGE_SEC = 1.2   # [s] この隙間までは同じ区間として繋ぐ（ログの取りこぼし対策）
NO_BLOCKER = -1.0  # blocking_gap のセンチネル
MIN_SEC = 0.5      # [s] これ未満の区間は数えない


def parse_log(path):
    """(t, 出所, 実車速, blocking_gap) の列を返す。t はログ先頭からの相対秒。"""
    rows = []
    with open(path, errors="ignore") as f:
        for ln in f:
            m = LINE.search(ln)
            if not m:
                continue
            # 出所には ANSI エスケープが混ざる（実データで確認）。
            # ⚠️ 素直に rstrip(")") すると `↩️Lane(復帰済)` の正当な括弧まで落ちる。
            #    括弧が釣り合っている間だけ末尾を削る。
            src = m.group("src").split("\x1b")[0]
            while src.endswith(")") and src.count(")") > src.count("("):
                src = src[:-1]
            rows.append((float(m.group("t")), src,
                         float(m.group("v")), float(m.group("gap"))))
    if not rows:
        return []
    t0 = rows[0][0]
    return [(t - t0, s, v, g) for t, s, v, g in rows]


def segments(rows):
    """出所が 🔄Overtake だった連続区間を切り出す。"""
    out, cur = [], None
    for i, (t, src, v, g) in enumerate(rows):
        is_ot = src.startswith(OVERTAKE)
        if is_ot:
            if cur is None:
                cur = dict(t0=t, rows=[], after=None)
            elif t - cur["rows"][-1][0] > BRIDGE_SEC:
                out.append(cur)
                cur = dict(t0=t, rows=[], after=None)
            cur["rows"].append((t, v, g))
        elif cur is not None:
            cur["after"] = src          # 何のモードへ抜けたか
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return [s for s in out
            if len(s["rows"]) >= 2 and s["rows"][-1][0] - s["t0"] >= MIN_SEC]


def stats(seg):
    ts = [r[0] for r in seg["rows"]]
    vs = [r[1] for r in seg["rows"]]
    gs = [r[2] for r in seg["rows"] if r[2] != NO_BLOCKER]
    dur = ts[-1] - ts[0]
    stopped = sum(tb - ta for (ta, va), (tb, _) in
                  zip(zip(ts, vs), zip(ts[1:], vs[1:])) if va < 1.0 and tb - ta < 2.0)
    d = dict(sec=dur, v_med=statistics.median(vs), v_max=max(vs),
             stopped=stopped, after=seg["after"] or "(記録終端)", n=len(ts))
    if len(gs) >= 2:
        d["gap0"], d["gap1"] = gs[0], gs[-1]
        d["gap_min"] = min(gs)
        # 区間中に車間をどれだけ詰めたか[m/s]。負なら離されている。
        d["closing"] = (gs[0] - gs[-1]) / dur if dur > 0 else 0.0
    else:
        d["gap0"] = d["gap1"] = d["gap_min"] = d["closing"] = float("nan")
    return d


def logs_of(target):
    """自車(d1)のログだけを返す。

    ⚠️ `**/autoware.log` で拾うと相手(d2)のログまで混ざる。相手は別構成で
       `📤 出力` を出さないので警告が出るだけだが、将来 d2 が同じ実装になったら
       **相手の追い越しをこちらの成績として数えてしまう**。明示的に d1 を採る。
    """
    if target.endswith(".log"):
        return [target]
    d1 = sorted(glob.glob(f"{target}/d1/autoware.log"))
    if d1:
        return d1
    return sorted(glob.glob(f"{target}/autoware.log"))


def collect(targets):
    segs = []
    for tgt in targets:
        for lg in logs_of(tgt):
            rows = parse_log(lg)
            if not rows:
                print(f"  ⚠️ 📤出力 行が無い: {lg}")
                continue
            s = segments(rows)
            run = os.path.basename(os.path.dirname(os.path.dirname(lg))) or lg
            tot = rows[-1][0] - rows[0][0]
            ot = sum(x["rows"][-1][0] - x["t0"] for x in s)
            print(f"  {run}: 追い越しモード {len(s)}区間 / "
                  f"占有 {100.0 * ot / tot:.1f}% （記録 {tot:.0f}s）")
            segs += s
    return segs


def med(v):
    return statistics.median(v) if v else float("nan")


def report(name, segs, show_list=False):
    print(f"\n===== {name}")
    if not segs:
        print("  追い越しモードの区間が0件 — BT が一度も切り替えていない")
        return None
    S = [stats(s) for s in segs]
    if show_list:
        print(f"\n  {'t0':>7}{'長さ':>6}{'速度':>7}{'停止':>6}"
              f"{'gap開始':>8}{'gap終':>7}{'最小':>6}{'詰め':>7}  次のモード")
        for seg, d in zip(segs, S):
            print(f"  {seg['t0']:7.1f}{d['sec']:6.1f}{d['v_med']:7.2f}{d['stopped']:6.1f}"
                  f"{d['gap0']:8.2f}{d['gap1']:7.2f}{d['gap_min']:6.2f}"
                  f"{d['closing']:+7.2f}  {d['after']}")
    print(f"  区間 {len(S)}件   合計 {sum(d['sec'] for d in S):.0f}s")
    print(f"  区間の長さ   中央 {med([d['sec'] for d in S]):6.1f}s")
    print(f"  区間中の速度 中央 {med([d['v_med'] for d in S]):6.2f}m/s  "
          f"(上位チームの追走中 7.2-8.2)")
    print(f"  区間中の停止 中央 {med([d['stopped'] for d in S]):6.1f}s  "
          f"合計 {sum(d['stopped'] for d in S):.0f}s")
    cl = [d['closing'] for d in S if d['closing'] == d['closing']]
    print(f"  車間の詰め   中央 {med(cl):+6.2f}m/s  (負なら離されている)")
    gm = [d['gap_min'] for d in S if d['gap_min'] == d['gap_min']]
    print(f"  最小車間     中央 {med(gm):6.2f}m")
    # 区間の出口。Escape へ落ちたら「追い越しが詰まりに化けた」
    after = {}
    for d in S:
        after[d['after']] = after.get(d['after'], 0) + 1
    print("  出口: " + " / ".join(f"{k} {v}" for k, v in
                                  sorted(after.items(), key=lambda kv: -kv[1])))
    esc = sum(v for k, v in after.items() if "Escape" in k)
    print(f"  うち🆘Escapeへ転落 {esc}件 ({100.0 * esc / len(S):.0f}%)"
          "  ← 追い越しが詰まりに化けた回数")
    return S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("targets", nargs="*")
    ap.add_argument("--ab", action="store_true",
                    help="「名前 対象... vs 名前 対象...」の2群比較")
    ap.add_argument("--list", action="store_true", dest="show_list",
                    help="区間を1件ずつ出す（集計だけを信用しないこと）")
    a = ap.parse_args()

    if not a.ab:
        if not a.targets:
            ap.error("対象を1つ以上指定すること")
        print("読み込み:")
        report("全体", collect(a.targets), a.show_list)
        return

    groups, cur = [], None
    for tok in a.targets:
        if tok in ("--", "vs"):
            cur = None
        elif cur is None:
            cur = [tok, []]
            groups.append(cur)
        else:
            cur[1].append(tok)
    if len(groups) != 2:
        ap.error("「名前 対象... vs 名前 対象...」の2群で指定すること（区切りは vs）")

    res = []
    for name, targets in groups:
        print(f"読み込み [{name}]:")
        segs = collect(targets)
        res.append((name, report(name, segs, a.show_list)))

    (na, A), (nb, B) = res
    if A and B:
        print(f"\n===== {na} → {nb}（BTが追い越しモードだった区間のみ）")
        f = lambda S, k: med([d[k] for d in S if d[k] == d[k]])   # noqa: E731
        print(f"  区間数       {len(A):5d}  → {len(B):5d}")
        print(f"  区間中の速度 {f(A,'v_med'):5.2f}  → {f(B,'v_med'):5.2f} m/s  ← 勝ち筋はここ")
        print(f"  車間の詰め   {f(A,'closing'):+5.2f}  → {f(B,'closing'):+5.2f} m/s")
        print(f"  区間の長さ   {f(A,'sec'):5.1f}  → {f(B,'sec'):5.1f} s")
        print(f"  区間中の停止 {f(A,'stopped'):5.1f}  → {f(B,'stopped'):5.1f} s")
        print(f"  最小車間     {f(A,'gap_min'):5.2f}  → {f(B,'gap_min'):5.2f} m")
        ea = sum(1 for d in A if "Escape" in d['after'])
        eb = sum(1 for d in B if "Escape" in d['after'])
        print(f"  Escape転落率 {100.0*ea/len(A):4.0f}% → {100.0*eb/len(B):4.0f}%")
        print("\n  ⚠️ 区間は独立でない（1回詰まると以降の交通が変わる）。擬似反復として読むこと。")
        print("  ⚠️ ログは約1.7Hz。1tickの跳ねはここでは見えない。")


if __name__ == "__main__":
    main()
