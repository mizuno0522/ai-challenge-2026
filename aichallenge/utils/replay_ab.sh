#!/usr/bin/env bash
# **相手を記録どおり再生する決定論ハーネス**で任意の env を ABBA する（1台構成）。
#
#   AB_VAR=MPPI_OVERLAP_ACTIVE AB_ON=3.0 AB_OFF=0.0 AB_LABEL=ACT3 RACES=4 \
#       aichallenge/utils/replay_ab.sh
#
# 【なぜ 3台ハーネスより良いか・2026-08-24】3台構成の相手は**閉ループのエージェント**
# （P2 はフル Autoware）なので、処置で自車の軌跡が変われば**曝露そのものが変わる**。
# 実測: lane_pick の A/B で PICK 側の B が 2.7→40.0（15倍）に振れ、結果が1本に支配された。
# 再生なら相手の位置が**両アームで完全同一**になり、その交絡が消える。
# ⚠️ 消えるのは**相手側だけ**。自車の到達時刻は固定できないので、窓への載り方は毎本記録すること。
# ⚠️ ゴーストは AWSIM 上に**実体を持たない**。接触・罰・wall は測れない（すり抜ける）。
#    測れるのは「**どちらの側を選んだか / 止まる判断をしたか**」。安全側は必ず3台で確認する。
set -u
cd "$(dirname "$0")/../.." || exit 1
bash aichallenge/utils/run_preflight.sh || exit 1

RACES=${RACES:-4}
AB_VAR=${AB_VAR:-MPPI_LANE_PICK_M}
AB_OFF=${AB_OFF:-0.0}
AB_ON=${AB_ON:-10.0}
AB_LABEL=${AB_LABEL:-ON}
NPZ=${NPZ:-/output/race49_rivals.npz}
STARTAT=${STARTAT:-292}      # 窓の中央（記録 t=305.3-326.7 の中心 316 に自車の通過を載せる）
TO=${TO:-240}
MAN="output/replay_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN  ($AB_VAR: $AB_OFF vs $AB_ON / start-at $STARTAT / RACES=$RACES)"
BAD=0

race() {
    local V=$1 LBL=$2
    docker ps -aq | xargs -r docker rm -f >/dev/null 2>&1
    make down >/dev/null 2>&1
    sleep 4
    local LD RUN start
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 1" RACE_TIMEOUT="$TO" ROS_DOMAIN_ID=0 \
        docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz RACE_TIMEOUT="$TO" \
        CONTROL_STACK=mppi env -u GHOST_RACELINE "$AB_VAR=$V" \
        docker compose -p 1 up -d autoware >/dev/null 2>&1
    sleep 5
    make awsim-request-start >/dev/null 2>&1
    LOG_DIR="$LD" ROS_DOMAIN_ID=1 \
        CMD="python3 /output/replay_rivals.py $NPZ --start-at $STARTAT" \
        docker compose run -T --rm --no-deps autoware-command >/dev/null 2>&1 &
    local RPID=$!
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9]*-[0-9]*' \
        -printf '%T@ %f\n' | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt $((TO + 200)) ] && break
        sleep 10
    done
    sleep 12
    kill $RPID 2>/dev/null
    # ⚠️ `docker compose run` の残骸は必ず消す（居残りで23分の走行を失った前例）
    docker ps -aq | xargs -r docker rm -f >/dev/null 2>&1
    make down >/dev/null 2>&1

    local lg="output/$RUN/d1/autoware.log" hz laps
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$lg" 2>/dev/null | grep -oE '[0-9.]+' | sort -n |
        awk '{x[NR]=$1} END{if(NR)printf "%.1f",x[int((NR+1)/2)];else printf "NA"}')
    laps=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    print('%.2f'%[x for x in d['vehicles'] if x['vehicle_number']==1][0]['lap_count'])
except Exception: print('NA')" 2>/dev/null)
    printf '%s\t%s\t%sHz\t%s周\n' "$RUN" "$LBL" "$hz" "$laps" | tee -a "$MAN"
    # 劣化の自動検出（2本続いたら中断）
    if [ "$hz" != "NA" ] && awk "BEGIN{exit !($hz < 29.5)}"; then
        BAD=$((BAD + 1))
        echo "⚠️ Hz $hz が閾値割れ（連続 $BAD）" >&2
    else BAD=0; fi
    local sw
    sw=$(free -m | awk '/^Swap:/{print $3}')
    [ "${sw:-0}" -gt 500 ] && { echo "❌ swap ${sw}MB。中断する" >&2; BAD=9; }
}

for i in $(seq 1 "$RACES"); do
    if [ $((i % 2)) -eq 1 ]; then
        race "$AB_OFF" BASE; [ "$BAD" -ge 2 ] && break
        race "$AB_ON" "$AB_LABEL"; [ "$BAD" -ge 2 ] && break
    else
        race "$AB_ON" "$AB_LABEL"; [ "$BAD" -ge 2 ] && break
        race "$AB_OFF" BASE; [ "$BAD" -ge 2 ] && break
    fi
done
[ "$BAD" -ge 2 ] && echo "❌ 劣化のため中断した（Hz/swap）" >&2
echo "=== 完了 ==="; cat "$MAN"
