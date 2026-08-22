#!/usr/bin/env bash
# MPC 対 MPPI の一騎打ち + **軽いゴースト1台**（クラウドの3台構成に寄せる）。
#
#   aichallenge/utils/duel3.sh              # 既定 2戦（まず制御周期の実測用）
#   RACES=8 GHOST_KMH=18 aichallenge/utils/duel3.sh
#
# 【なぜフルスタックの3台目にしないか・2026-08-22】
# Autoware を3台立てると CPU が飽和し、mpc_controller の制御周期が
# **40Hz → 13.6Hz** に落ちる（実測 run 20260731-003129）。2台でも
# **load 19.18 / 12コア**とすでに超過している。
# ⚠️ そして致命的なのは**劣化が非対称**なこと:
#     MPC の1tick 最悪 **93.3ms** / MPPI の p95 **7.7ms**（同一走行の実測）
# CPU が詰まると **MPC だけが大きく劣化**する ＝ 3台化そのものが MPPI に
# 下駄を履かせる。だから3台目は **Pure Pursuit だけの軽いゴースト**にする
# （bt_navigator も MPC も積まない = overtake-ab の RIVAL_SIMPLE と同じ構成）。
#
# 【妥当性ゲート】制御周期は壁ペナルティを作る隠れ変数なので、
# **周期が落ちた走行は捨てる**。閾値は MIN_HZ（既定 30.0）。
# ⚠️ 現状 MPPI 側は「達成周期」をログに出していない（solve時間だけ）。
#    出るようにしてから本採用すること。それまでこのゲートは MPC 側にしか掛からない。
set -u
cd "$(dirname "$0")/../.." || exit 1

RACES=${RACES:-2}
GHOST_KMH=${GHOST_KMH:-18}
MIN_HZ=${MIN_HZ:-30.0}
DEADLINE=${DEADLINE:-900}
SETTLE=${SETTLE:-20}
MANIFEST="output/duel3_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MANIFEST"
echo "manifest: $MANIFEST  (RACES=$RACES ゴースト${GHOST_KMH}km/h MIN_HZ=$MIN_HZ)"

race_one() { # $1=slot1 $2=slot2   （slot3 は常にゴースト）
    local s1=$1 s2=$2
    make down >/dev/null 2>&1; sleep 3
    local LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 \
        docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    for p in 1 2 3; do
        if [ "$p" = "3" ]; then
            # 軽いゴースト: PP のみ。bt_navigator も MPC も積まない
            LOG_DIR="$LD" ROS_DOMAIN_ID=3 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
                CONTROL_METHOD=pure_pursuit PP_TRAJECTORY=planned HYBRID_PP=false \
                USE_STUCK_RECOVERY=true USE_BT_NAVIGATOR=false USE_MPPI=false \
                PP_HARD_SPEED_LIMIT=$(python3 -c "print($GHOST_KMH/3.6)") \
                docker compose -p 3 up -d autoware >/dev/null 2>&1
        else
            local st=$s1; [ "$p" = "2" ] && st=$s2
            LOG_DIR="$LD" ROS_DOMAIN_ID=$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
                CONTROL_STACK="$st" env -u GHOST_RACELINE \
                docker compose -p $p up -d autoware >/dev/null 2>&1
        fi
    done
    sleep 5
    make awsim-request-start >/dev/null 2>&1

    local RUN start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
        -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep "$SETTLE"; make down >/dev/null 2>&1

    local line="$RUN"
    for p in 1 2; do
        local want=$s1; [ "$p" = "2" ] && want=$s2
        local lg="output/$RUN/d$p/autoware.log" a b actual hz res
        a=$(grep -c 'mppi_controller' "$lg" 2>/dev/null); a=${a:-0}
        b=$(grep -cE '\[mpc_controller' "$lg" 2>/dev/null); b=${b:-0}
        if [ "$a" -gt 0 ] && [ "$b" -eq 0 ]; then actual=mppi
        elif [ "$b" -gt 0 ] && [ "$a" -eq 0 ]; then actual=mpc
        else actual="AMBIG($a/$b)"; fi
        hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$lg" 2>/dev/null | grep -oE '[0-9.]+' |
             sort -n | awk '{x[NR]=$1} END{if(NR)printf "%.1f",x[int((NR+1)/2)];else print "NA"}')
        res=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    v=[x for x in d['vehicles'] if x['vehicle_number']==$p][0]
    q=json.load(open('output/$RUN/d$p-result-details.json'))
    print('%d周/%.1f秒/罰%d/%d位'%(v['lap_count'],v['total_lap_time'],
          q.get('penalty_count',-1),v['final_position']))
except Exception: print('NA')" 2>/dev/null)
        local ok=OK; [ "$actual" != "$want" ] && ok='**MISMATCH**'
        # 妥当性ゲート（MPC 側のみ。MPPI は達成周期を出していない）
        if [ "$hz" != "NA" ] && awk "BEGIN{exit !($hz < $MIN_HZ)}"; then ok="$ok/**低周期${hz}Hz**"; fi
        line="$line\td$p:$want/$actual/$ok ${hz}Hz $res"
    done
    printf '%b\n' "$line" | tee -a "$MANIFEST"
}

for i in $(seq 1 "$RACES"); do
    echo "--- race $i/$RACES ---"
    if [ $((i % 2)) -eq 1 ]; then race_one mpc mppi; else race_one mppi mpc; fi
done
echo "=== 完了 ==="; cat "$MANIFEST"
