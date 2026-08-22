#!/usr/bin/env bash
# 復帰の修正 ①② の **退行チェック**。効果の A/B ではない。
#
# 【なぜ効果を測らないか・2026-08-23 利用者の判断】
# run32 型（1回の壁接触から219秒・36サイクル）は**ローカルでの再現が難しい**。
# 実測: 3台6戦での MPPI 側の脱出は 2/4本・**最大 cycle 0-1 で正常完了**しており、
# ランダムな走行では**修正が効く場面をほとんど踏まない**（＝検出力がほぼ無い）。
# 無理に A/B して「差なし」を出すと、それは**無情報**であって「効かない」ではない。
#
# そこで判断を2つに分ける:
#   効果  … **機構が明確であること**で担保する（前方0.60mへ +2.000m/s を出していた／
#           打ち切りが次回の抑止を自分で無効化していた。どちらもログで確認済み）
#   安全  … **このスクリプトで測る**。通常走行が壊れていないこと。
#
# 主指標: 総秒・隅p10・<0.15m 滞在率・周回。**悪化していなければ採用**。
# ⚠️ 「良くなった」は主張しない。ここで測れるのは退行の有無だけ。
set -u
cd "$(dirname "$0")/../.." || exit 1

REPEATS=${REPEATS:-2}
DEADLINE=${DEADLINE:-700}
MAN="output/escape_reg_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN (REPEATS=$REPEATS)"

solo() { # $1=ラベル $2..=env
    local label=$1
    shift
    local envs=("$@")
    make down >/dev/null 2>&1
    sleep 3
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 1" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    env "${envs[@]}" LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_STACK=mppi docker compose -p 1 up -d autoware >/dev/null 2>&1
    sleep 5
    make awsim-request-start >/dev/null 2>&1
    local RUN start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9]*-[0-9]*' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep 15
    make down >/dev/null 2>&1
    local res esc
    esc=$(grep -c "スタック脱出" "output/$RUN/d1/autoware.log" 2>/dev/null)
    res=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json')); v=d['vehicles'][0]
    print('%d周/%.1f秒/最速%.1f'%(v['lap_count'],v['total_lap_time'],v['min_lap_time']))
except Exception: print('NA')" 2>/dev/null)
    printf '%s\t%s\t%s\t%s\t脱出行=%s\n' "$RUN" "$label" "${envs[*]}" "$res" "${esc:-0}" | tee -a "$MAN"
}

for _ in $(seq 1 "$REPEATS"); do
    solo "OFF" "ESCAPE_FWD_GATE=0.0" "ESCAPE_REV_SKIP=0.0"
    solo "ON" "ESCAPE_FWD_GATE=2.0" "ESCAPE_REV_SKIP=1.0"
done
echo "=== 完了 ==="
cat "$MAN"
