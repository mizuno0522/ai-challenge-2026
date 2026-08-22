#!/usr/bin/env bash
# MPC + MPPI + 這うゴースト の3台で**何度も走って経験を積む**。
#
#   aichallenge/utils/campaign3.sh            # 既定 12戦（スロット6通り × 2巡）
#   RACES=24 aichallenge/utils/campaign3.sh
#
# 【なぜ A/B でなく「反復」か・2026-08-23 利用者の指摘】
# 「まだ経験不足」。実際そのとおりで、MPPI は
#   ・単独走行 … 退行チェックにしか使えない（**脱出が1度も発火しない**）
#   ・3台6戦   … 脱出は 2/4本・最大 cycle 0-1 で正常完了
# ＝ **run32 型（1回の接触から219秒・36サイクル）をローカルで一度も踏んでいない**。
# 直した①②が効く場面も、まだ知らない失敗も、**交通の中で数を走らないと出てこない**。
#
# なのでこれは仮説検定ではなく **失敗モードの棚卸し**。1戦ごとに署名を自動抽出して
# 貯める。差の検定はしない（そのための n も揃えない）。
#
# ⚠️ ゴーストは `ghost_race130_d3.csv` を**そのまま再生**（速度列あり・中央2.42m/s・
#    1.5-3.0帯に73.6%・想定ラップ≒147秒）＝ ピアが測った失点の最悪帯。
# ⚠️ スロットは6通りを巡回（2台構成で P2 が 8/8 勝つほど位置の効果が強かったため）。
set -u
cd "$(dirname "$0")/../.." || exit 1
# ⚠️ 走行前チェック。居残りコンテナ・高負荷・既定値の不整合で止める（3回事故った）
bash aichallenge/utils/run_preflight.sh || exit 1

RACES=${RACES:-12}
GHOST_LINE=${GHOST_LINE:-ghost_race130_d3.csv}
GHOST_KMH=${GHOST_KMH:-18.0} # csv の最大4.24m/s を束縛しない安全弁
DEADLINE=${DEADLINE:-1200}
MAN="output/campaign3_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN  (RACES=$RACES)"
ARR=("mpc mppi ghost" "mppi mpc ghost" "mpc ghost mppi"
    "mppi ghost mpc" "ghost mpc mppi" "ghost mppi mpc")

race_one() {
    local S=("$1" "$2" "$3")
    make down >/dev/null 2>&1
    sleep 3
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    for p in 1 2 3; do
        local st="${S[$((p - 1))]}"
        if [ "$st" = "ghost" ]; then
            LOG_DIR="$LD" ROS_DOMAIN_ID=$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
                CONTROL_METHOD=pure_pursuit PP_TRAJECTORY=planned HYBRID_PP=false \
                USE_STUCK_RECOVERY=true USE_BT_NAVIGATOR=false USE_MPPI=false \
                GHOST_RACELINE="$GHOST_LINE" \
                PP_HARD_SPEED_LIMIT=$(python3 -c "print($GHOST_KMH/3.6)") \
                docker compose -p $p up -d autoware >/dev/null 2>&1
        else
            LOG_DIR="$LD" ROS_DOMAIN_ID=$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
                CONTROL_STACK="$st" env -u GHOST_RACELINE \
                docker compose -p $p up -d autoware >/dev/null 2>&1
        fi
    done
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
    sleep 20
    make down >/dev/null 2>&1

    # ---- 1戦ぶんの失敗署名を抽出して貯める ----
    local line="$RUN"
    for p in 1 2; do
        local want="${S[$((p - 1))]}"
        [ "$want" = "ghost" ] && continue
        local lg="output/$RUN/d$p/autoware.log" a b who cyc esc res hz
        a=$(grep -c 'mppi_controller' "$lg" 2>/dev/null)
        a=${a:-0}
        b=$(grep -cE '\[mpc_controller' "$lg" 2>/dev/null)
        b=${b:-0}
        if [ "$a" -gt 0 ] && [ "$b" -eq 0 ]; then
            who=mppi
        elif [ "$b" -gt 0 ] && [ "$a" -eq 0 ]; then
            who=mpc
        else who="AMBIG"; fi
        cyc=$(grep -oE "cycle=[0-9]+" "$lg" 2>/dev/null | grep -oE "[0-9]+" | sort -n | tail -1)
        esc=$(grep -c "スタック脱出を継続中" "$lg" 2>/dev/null)
        esc=${esc:-0}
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
        local ok=OK
        [ "$who" != "$want" ] && ok='**MISMATCH**'
        line="$line\tP$p:$who/$ok $res 最大cycle=${cyc:-0} 脱出継続=$esc ${hz}Hz"
    done
    printf '%b\n' "$line" | tee -a "$MAN"
}

for i in $(seq 1 "$RACES"); do
    cfg="${ARR[$(((i - 1) % 6))]}"
    echo "--- race $i/$RACES : $cfg ---"
    # shellcheck disable=SC2086
    race_one $cfg
done
echo "=== 完了 ==="
cat "$MAN"
