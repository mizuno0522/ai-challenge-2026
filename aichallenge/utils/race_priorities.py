#!/usr/bin/env python3
"""レースで効く2点だけを直接測る。

  1. スタックしていないか
  2. 相手より遅くなっていないか（追従で終わらず抜けているか）

なぜ専用に作るのか
------------------
既存の overtake_ab_metrics.py は「指令した横オフセットをどれだけ実現したか」、
pass_count.py は「順位が入れ替わった回数」を見る。どちらも必要だが、
**負ける直接の理由**は別のところにある。実測の積み重ね:

  - [[traffic_is_the_bottleneck_20260804]] レースの53%が v<3m/s、着手170回すべて見送り
  - [[race_20260803_won_but_never_passed]] 追従に51%・約127秒ロス、横に一度も出ていない
  - [[close_quarters_speed_is_the_gap]] 他車5m以内での自車 1.98m/s に対し上位 6.38m/s
  - [[stopping_costs_15_seconds]] 全開でも実加速 0.36〜0.58m/s^2、0->5m/s に10秒超
  - レース42(2026-08-07, 勝利) 追い越し着手の結末は見送り35/打ち切り11/**成功0**

つまり「止まったら15秒失う」「相手に合わせたら永久に抜けない」の2つが効いている。
ここではその2つを、周回タイムを経由せずに秒数で出す。

使い方:
    python3 race_priorities.py <run_dir> [<run_dir> ...]
    python3 race_priorities.py <autoware.log> ...
"""
import os
import re
import sys
from collections import Counter

PAT_T = re.compile(r"\[(\d{10})\.(\d{3})")
# bt_navigator の 📤 出力行。実車速と出所が1行に入っている。
PAT_OUT = re.compile(r"出所=(\S+).*?実車速=([\d.]+)m/s")
PAT_LAP = re.compile(r"Lap (\d+) completed! Lap time: ([\d.]+)")
PAT_HZ = re.compile(r"Ave: ([\d.]+) Hz")
# 追従層: 🚗💨 車間追従: gap=..m (target=..m) ego=..m/s rival=..m/s -> v_cmd=..m/s (開放下限=..m/s)
PAT_FOLLOW = re.compile(
    r"車間追従: gap=([\d.]+)m .*?ego=([\d.]+)m/s rival=([\d.]+)m/s -> v_cmd=([\d.]+)m/s")
# 緊急停止: 🛑 EmergencyStop: gap=..m -> v_target=..m/s (相手=..m/s 開放下限=..m/s
PAT_EMERG = re.compile(
    r"EmergencyStop: gap=([\d.]+)m -> v_target=([\d.]+)m/s \(相手=([\d.]+)m/s")

STOP_V = 0.5      # これ未満を「止まっている」とみなす[m/s]
SLOW_V = 3.0      # これ未満を「詰まっている」とみなす[m/s]


def strip_ansi(s):
    return re.sub(r"\x1b\[[0-9;]*m", "", s)


def find_log(path):
    if os.path.isfile(path):
        return path
    for cand in (os.path.join(path, "d1", "autoware.log"),
                 os.path.join(path, "autoware.log")):
        if os.path.isfile(cand):
            return cand
    return None


def analyse(path):
    log = find_log(path)
    if not log:
        print(f"{path}: autoware.log が見つからない")
        return

    src_time = Counter()      # 出所ごとの秒数
    v_by_src = {}             # 出所ごとの速度サンプル
    stopped = slow = total = 0.0
    prev_t = None
    laps, hz = [], []
    follow = []               # (gap, ego, rival, v_cmd)
    emerg = []                # (gap, v_target, rival)
    escapes = 0
    giveups = 0
    stuck_detect = 0

    with open(log, errors="ignore") as f:
        for raw in f:
            line = strip_ansi(raw)
            mt = PAT_T.search(line)
            t = float(mt.group(1)) + float(mt.group(2)) / 1000.0 if mt else None

            m = PAT_OUT.search(line)
            if m and t is not None:
                src, v = m.group(1), float(m.group(2))
                dt = 0.6 if prev_t is None else min(max(t - prev_t, 0.0), 2.0)
                prev_t = t
                src_time[src] += dt
                v_by_src.setdefault(src, []).append(v)
                total += dt
                if v < STOP_V:
                    stopped += dt
                if v < SLOW_V:
                    slow += dt

            mf = PAT_FOLLOW.search(line)
            if mf:
                follow.append(tuple(float(g) for g in mf.groups()))
            me = PAT_EMERG.search(line)
            if me:
                emerg.append(tuple(float(g) for g in me.groups()))

            if "🆘" in line:
                escapes += 1
            if "🏳️" in line:
                giveups += 1
            if "スタック検知" in line or "STUCK detected" in line:
                stuck_detect += 1
            ml = PAT_LAP.search(line)
            if ml:
                laps.append(float(ml.group(2)))
            mh = PAT_HZ.search(line)
            if mh:
                hz.append(float(mh.group(1)))

    print(f"\n===== {path} =====")
    if hz:
        lo = min(hz)
        flag = "" if lo >= 30.0 else "  ⚠️ 30Hz を下回った区間あり。結果を信じる前に確認"
        print(f"制御周期: 平均 {sum(hz)/len(hz):.1f} Hz / 最低 {lo:.1f} Hz{flag}")
    if laps:
        print(f"周回: {len(laps)}周  " + " ".join(f"{x:.1f}" for x in laps))

    if total <= 0:
        print("📤 出力行が無いため、状態別の集計ができない（古いビルドのログ）")
    else:
        print(f"\n--- 1. 止まっていないか（総計 {total:.0f}秒）---")
        print(f"  v<{STOP_V}m/s : {stopped:6.1f}秒 ({stopped/total*100:4.1f}%)   ← 止まると"
              f"復帰に10秒超かかる")
        print(f"  v<{SLOW_V}m/s : {slow:6.1f}秒 ({slow/total*100:4.1f}%)")
        print(f"  スタック検知 {stuck_detect}回 / 🆘脱出 {escapes}行 / 🏳️諦め {giveups}回")

        print(f"\n--- 2. 状態別の時間と速度 ---")
        for src, sec in src_time.most_common():
            vs = v_by_src[src]
            print(f"  {src:<24} {sec:6.1f}秒 ({sec/total*100:4.1f}%)  "
                  f"平均 {sum(vs)/len(vs):.2f} m/s")

    if follow:
        n = len(follow)
        match = sum(1 for _, _, r, c in follow if abs(c - r) < 0.05)
        below = sum(1 for _, _, r, c in follow if c < r - 0.05)
        print(f"\n--- 3. 追従: 相手を追い越せる指令を出しているか（{n}件）---")
        print(f"  指令が相手速度と同じ  : {match:4d} ({match/n*100:4.1f}%)"
              f"   ← 車間は永久に縮まらない")
        print(f"  指令が相手速度より遅い: {below:4d} ({below/n*100:4.1f}%)"
              f"   ← 車間が開く")
        print(f"  指令が相手速度より速い: {n-match-below:4d} "
              f"({(n-match-below)/n*100:4.1f}%)  ← 追いつける唯一の場合")
        print(f"  平均 gap {sum(g for g,_,_,_ in follow)/n:.2f}m / "
              f"相手 {sum(r for _,_,r,_ in follow)/n:.2f} m/s / "
              f"指令 {sum(c for _,_,_,c in follow)/n:.2f} m/s")

    if emerg:
        n = len(emerg)
        bad = sum(1 for _, v, r in emerg if v < r - 0.5)
        worst = max(emerg, key=lambda x: x[2] - x[1])
        print(f"\n--- 4. 緊急停止: 走り去る相手に止められていないか（{n}件）---")
        print(f"  相手より0.5m/s以上遅い指令: {bad:4d} ({bad/n*100:4.1f}%)")
        print(f"  最悪: gap={worst[0]:.2f}m 指令={worst[1]:.2f}m/s "
              f"相手={worst[2]:.2f}m/s  ← 相手はもう走り去っている")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    for p in sys.argv[1:]:
        analyse(p)
