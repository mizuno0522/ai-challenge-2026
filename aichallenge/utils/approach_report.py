#!/usr/bin/env python3
"""接近エピソードを単位にして A/B を判定する。

【なぜ作ったか・2026-08-17】
3日で A/B を4件回して採用ゼロ。原因の一つが**希釈率**だった:

    床の解除 A/B: 処置が触るのは全体の 24% → 必要 **476本/群** → 判定不能

一般解は「指標の単位を、処置が触る事象にそろえる」。前走車まわりの処置
（緊急制動・床・追い越しゲート）が触るのは**前走車への接近**なので、
そこを単位にすれば希釈率は 1.0 になる。

    接近エピソード = 📤 の blocking_gap が 12m 以内に入ってから抜けるまで
    実測（現行ビルド42本）: **11.3回/走行**、合計 **95秒/走行**（1本450秒の21%）

主要な結果指標は「接近中に止まったか」(実車速<0.5)。実測 **37.6%**。

【必要本数】⚠️ **2026-08-17 訂正。最初に出した 12/32ペアは誤り。**

    ❌ 12ペア/32ペア … クラウド実戦のレース間SD(0.165)と実戦の基準値(0.385)で計算
    ✅ **36ペア/100ペア** … ローカル A/A で**実測した**ペア内差分SD(0.279)と
                            ローカルの基準値(0.261)で計算

誤りの中身は2つ:
  ① 判定に使うのは**ローカルの**基準値(0.261)なのに、実戦の値(0.385)で delta を作った
  ② 差分SDを SD*sqrt(2)=0.233 と推定したが、A/A の実測は **0.279**（1.20倍）

    削減幅   推定(誤)    A/A実測(正)
      50%     25ペア      **36ペア**
      30%     70ペア     **100ペア**
      20%    156ペア      224ペア

⚠️ **必要本数は A/A で実測した差分SDから出すこと。** 別母集団の分散からの外挿は
   系統的に楽観する。これは [[measurement_validity_checklist]] の系。

【なぜローカルは荒れるか・どう直すか】
ローカルは1本あたり接近 **7回**（クラウド実戦は 11-14回）しかないので率が荒れる。
★対策: **遅いゴースト**で事象率を上げる（既知: d3 で事象率12倍）。
   率でなく「止まった回数」に替えても 50%削減 50ペアで、改善しない。

⚠️ blocking_gap は 📤 出力行にしか出ず、📤 は 500ms スロットル。
   絶対数は過小になるが、両アーム同条件なので比較には使える。
"""
import glob
import os
import re
import statistics
import sys

TS = re.compile(r"\[(\d+\.\d+)\]")
OUT = re.compile(
    r"📤 出力: 出所=(\S+) v_traj=([\d.]+)→([\d.]+)m/s "
    r".*?実車速=([-\d.]+)m/s blocking_gap=([-\d.]+)m"
)
NEAR_M = 12.0      # 接近とみなす車間
STOP_V = 0.5       # 「止まった」の閾値
MIN_TICKS = 3      # これ未満は一時的なちらつきとして捨てる


def episodes(path):
    """1本のログから接近エピソードを取り出す。"""
    seq = []
    try:
        fh = open(path, errors="ignore")
    except OSError:
        return []
    with fh:
        for ln in fh:
            m = TS.search(ln)
            o = OUT.search(ln)
            if m and o:
                seq.append({
                    "t": float(m.group(1)),
                    "src": o.group(1),
                    "cmd": float(o.group(3)),
                    "v": float(o.group(4)),
                    "gap": float(o.group(5)),
                })
    eps, cur = [], None
    for x in seq:
        if 0.0 <= x["gap"] < NEAR_M:
            if cur is None:
                cur = []
            cur.append(x)
        else:
            if cur and len(cur) >= MIN_TICKS:
                eps.append(cur)
            cur = None
    if cur and len(cur) >= MIN_TICKS:
        eps.append(cur)
    return eps


def summarize(path):
    eps = episodes(path)
    if len(eps) < 3:
        return None
    mins = [min(x["gap"] for x in e) for e in eps]
    stopped = [e for e in eps if min(x["v"] for x in e) < STOP_V]
    # 制動の開始 = 指令が接近中の最大値から 1.0m/s 以上落ちた最初の車間
    onsets = []
    for e in eps:
        peak = max(x["cmd"] for x in e)
        for x in e:
            if x["cmd"] < peak - 1.0:
                onsets.append(x["gap"])
                break
    return {
        "n_ep": len(eps),
        "stopped_frac": len(stopped) / len(eps),
        "stopped_n": len(stopped),
        "min_gap_med": statistics.median(mins),
        "under_2m_frac": sum(1 for g in mins if g < 2.0) / len(eps),
        "brake_onset_gap_med": statistics.median(onsets) if onsets else float("nan"),
        "sec_in_approach": sum(e[-1]["t"] - e[0]["t"] for e in eps),
    }


def main(paths):
    rows = []
    for p in paths:
        s = summarize(p)
        if s:
            rows.append((os.path.basename(p), s))
    if not rows:
        print("接近エピソードを含むログが無い")
        return
    print(f"=== 接近エピソード報告  {len(rows)}本 ===")
    keys = [
        ("n_ep", "接近回数/本", "{:.1f}"),
        ("stopped_frac", "★接近中に止まった率", "{:.3f}"),
        ("min_gap_med", "最接近 中央[m]", "{:.2f}"),
        ("under_2m_frac", "2m以内まで詰めた率", "{:.3f}"),
        ("brake_onset_gap_med", "制動開始の車間[m]", "{:.2f}"),
        ("sec_in_approach", "接近に費やした秒/本", "{:.0f}"),
    ]
    for k, lab, fmt in keys:
        v = [r[1][k] for r in rows if r[1][k] == r[1][k]]
        if not v:
            continue
        sd = statistics.stdev(v) if len(v) > 1 else 0.0
        print(f"  {lab:24s} 中央 {fmt.format(statistics.median(v)):>8s}"
              f"   SD {sd:.3f}   (n={len(v)})")
    print("\n  ⚠️ A/B の判定は**レース単位のこの率をペア内差分**で見ること。")
    print("     事象を独立と仮定すると必要本数を3倍ほど楽観する。")


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        args = sorted(glob.glob("output/*/d1/autoware.log"))
    expanded = []
    for a in args:
        expanded += glob.glob(os.path.join(a, "d1/autoware.log")) if os.path.isdir(a) else [a]
    main(expanded)
