#!/usr/bin/env bash
# **楔が再現するかだけ**を確かめる（A/B ではない）。
#
# 【なぜ probe か・2026-08-23】
# 利用者の判断で「脱出系の異常はローカル再現が難しいので無理に A/B しない」。
# 一方ピアは `RIVAL_SIMPLE=true GHOST_RACELINE=ghost_race130_d3.csv` で
# **出所の40%が🆘Escape・停止37%・楔が s=60-79 に集中**と報告している。
# 両者は両立しうる（「難しい」は通常走行の話、ピアのは特殊ハーネスの話）。
# **どちらが正しいかは2本走らせれば分かる**ので、それだけ測る。
#
# 判定: 1本あたり `cycle=` の最大値と `出所=🆘` の行数、停止秒。
#   高頻度で楔が出る → 効果測定が現実的。利用者に諮る
#   出ない           → 利用者の見立てどおり。効果測定は諦める（機構で判断する）
set -u
cd "$(dirname "$0")/../.." || exit 1
RUNS=${RUNS:-2}
MAN="output/wedge_probe_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN"
for _ in $(seq 1 "$RUNS"); do
    make down >/dev/null 2>&1
    sleep 3
    RIVAL_SIMPLE=true RIVAL_GHOST=ghost_race130_d3.csv RIVAL_VMAX=9.0 \
        CONTROL_STACK=mppi make overtake-ab >/dev/null 2>&1
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9]*-[0-9]*' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt 800 ] && break
        sleep 10
    done
    sleep 15
    make down >/dev/null 2>&1
    lg="output/$RUN/d1/autoware.log"
    cyc=$(grep -oE "cycle=[0-9]+" "$lg" 2>/dev/null | grep -oE "[0-9]+" | sort -n | tail -1)
    esc=$(grep -c "出所=🆘" "$lg" 2>/dev/null)
    cont=$(grep -c "スタック脱出を継続中" "$lg" 2>/dev/null)
    res=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    v=[x for x in d['vehicles'] if x['vehicle_number']==1][0]
    print('%d周/%.1f秒'%(v['lap_count'],v['total_lap_time']))
except Exception: print('NA')" 2>/dev/null)
    printf '%s\t最大cycle=%s\t🆘行=%s\t継続行=%s\t%s\n' \
        "$RUN" "${cyc:-0}" "${esc:-0}" "${cont:-0}" "$res" | tee -a "$MAN"
done
echo "=== 完了 ==="
cat "$MAN"
