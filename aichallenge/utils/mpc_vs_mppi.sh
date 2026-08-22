#!/usr/bin/env bash
# MPC 対 MPPI の総当たり競争。**制御器の入れ替え**（CONTROL_STACK）で比べる。
#
#   aichallenge/utils/mpc_vs_mppi.sh            # 既定 8ペア = 16走行 ≒ 2時間
#   PAIRS=2 aichallenge/utils/mpc_vs_mppi.sh    # 配線確認用
#
# 【なぜ ABBA か・2026-08-22】ピアが**処置ゼロ**で6ペア走らせたところ、
# **2本目が平均 +0.334m 良い**という順序効果が出た（完走も 4/6 対 6/6）。
# 順序を固定した paired design は処置と交絡する。ペアごとに順序を反転させる。
#
# 【なぜ 8ペアか】同じ実験の σ_diff = 0.444（隅p10）。必要ペア数は
#     0.15m → 69ペア(≒17時間・非現実的) / 0.30m → 17ペア / **0.44m → 8ペア**
# ＝ 8ペアで言えるのは「**差が 0.44m 以上あるか**」まで。小さい差は判定できない。
#
# 【操作チェックを必ず通す】config の echo は実効値ではない（今日 gain_var で確認:
# declare_parameter はしているが読み戻していないので launch 上書きが効かない）。
# **走行ごとに、意図した制御器が本当に起動したかをログで照合**し、外れた走行は捨てる。
set -u
cd "$(dirname "$0")/../.." || exit 1

PAIRS=${PAIRS:-8}
DEADLINE=${DEADLINE:-800}
SETTLE=${SETTLE:-20}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST="output/mpc_vs_mppi_${STAMP}.manifest"
: >"$MANIFEST"
echo "manifest: $MANIFEST  (PAIRS=$PAIRS  ABBA)"

run_one() { # $1 = mpc|mppi
    local stack=$1
    make down >/dev/null 2>&1
    sleep 3
    CONTROL_STACK="$stack" make overtake-ab >/dev/null 2>&1

    local RUN LOG start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
        -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    start=$(date +%s)
    while true; do
        [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    # ---- 操作チェック: 意図した制御器が本当に走ったか ----
    local saw_mppi saw_mpc actual laps secs
    saw_mppi=$(grep -c 'mppi_controller' "$LOG" 2>/dev/null)
    saw_mppi=${saw_mppi:-0}
    saw_mpc=$(grep -cE '\[mpc_controller' "$LOG" 2>/dev/null)
    saw_mpc=${saw_mpc:-0}
    if [ "$saw_mppi" -gt 0 ] && [ "$saw_mpc" -eq 0 ]; then
        actual=mppi
    elif [ "$saw_mpc" -gt 0 ] && [ "$saw_mppi" -eq 0 ]; then
        actual=mpc
    else actual="AMBIGUOUS(mppi=$saw_mppi,mpc=$saw_mpc)"; fi

    laps=$(grep -c 'Lap [0-9] completed' "$LOG" 2>/dev/null)
    laps=${laps:-0}
    secs=$(python3 -c "
import json,sys
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    print('%.1f'%float(d.get('rawDistanceScore') or d.get('totalTime') or 0))
except Exception: print('NA')" 2>/dev/null)

    local ok="OK"
    [ "$actual" != "$stack" ] && ok="**MISMATCH**"
    printf '%s\tintended=%s\tactual=%s\t%s\tlaps=%s\tsecs=%s\n' \
        "$RUN" "$stack" "$actual" "$ok" "$laps" "$secs" | tee -a "$MANIFEST"
}

for i in $(seq 1 "$PAIRS"); do
    echo "--- pair $i/$PAIRS ---"
    if [ $((i % 2)) -eq 1 ]; then
        run_one mpc
        run_one mppi
    else
        run_one mppi
        run_one mpc
    fi
done
echo "=== 完了。MISMATCH の走行は解析から除外すること ==="
cat "$MANIFEST"
