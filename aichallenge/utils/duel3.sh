#!/usr/bin/env bash
# MPC 対 MPPI の一騎打ち + **這うゴースト1台**（クラウドのダイナミクスに寄せる）。
#
#   aichallenge/utils/duel3.sh                    # 既定 6戦 = スロット1巡
#   RACES=12 GHOST_KMH=9.0 aichallenge/utils/duel3.sh
#
# 【ゴーストの速度・2026-08-22 実測から決定】
# コース長 343.6m。130-150秒ラップ = **2.29-2.64 m/s = 8.2-9.5 km/h**。
# これはピアが測った「捕まり」の**最悪帯 1.5-3.0m/s** にちょうど入る:
#     相手が停止(<0.5)     → 6.9秒で抜ける
#     相手が**這う(1.5-3.0)** → **14.6秒**。全捕まり時間の46%・**30.4秒/走行**
# ＝ 遅いゴーストは「realism のため」ではなく、**失点の本体を再現するため**。
#
# 【なぜフルスタックの3台目にしないか】
# Autoware 3台で CPU 飽和、制御周期 **40Hz → 13.6Hz**（実測 20260731-003129）。
# 2台でも load 19.18/12コアで既に超過。⚠️致命的なのは**劣化が非対称**なこと:
#     MPC の1tick 最悪 **93.3ms** / MPPI の p95 **7.7ms**
# CPU が詰まると **MPC だけが大きく劣化** ＝ 3台化が MPPI に下駄を履かせる。
# だから3台目は Pure Pursuit だけの軽いゴースト（bt_navigator も MPC も積まない）。
#
# 【スロットを完全に巡回する・2026-08-22 実測】
# 2台構成の5戦で **P2 が 5/5 勝った**。しかも感受性が正反対だった:
#     MPC  P1 292.0秒(罰4,1,4) / P2 257.5秒(罰0,0)  差 **34.5秒**
#     MPPI P1 275.1秒(罰0,0)   / P2 283.3秒(罰0,0,0) 差 8.2秒（逆向き）
# ＝ **勝敗はスロットで決まる**。3スロットなら 6通りを1巡させて均等に配る。
set -u
cd "$(dirname "$0")/../.." || exit 1
# ⚠️ 走行前チェック。居残りコンテナ・高負荷・既定値の不整合で止める（3回事故った）
bash aichallenge/utils/run_preflight.sh || exit 1

RACES=${RACES:-6}
# 【ゴーストは**クラウドの mcap から再生**する・2026-08-22】
# `extract_ghost.py` がクラウド実走の /v2x/vehicle_positions から
# **位置と速度の両方**を取り出して csv にしている（8列目が speed）。
#     ghost_race130_d3.csv  速度 中央 **2.42 m/s**（最小1.50 最大4.24）
#                           1.5-3.0m/s 帯に **73.6%** / 想定ラップ **≒147秒**
# ＝ ピアが測った失点の最悪帯（這う相手 1.5-3.0m/s ＝ 全捕まり時間の46%）そのもの。
# 線を固定するのは**決定的にするため** — 3台目が非決定的だと MPC と MPPI が
# 別の交通を経験して比較が壊れる。
GHOST_LINE=${GHOST_LINE:-ghost_race130_d3.csv}
# ⚠️ **速度キャップは csv の速度を潰さない値にすること。**
# 当初 9.0km/h(=2.5m/s) を掛けていたが、csv の最大は 4.24m/s なので
# **録画のプロファイルを頭打ちにして定速化していた**（＝再生の意味が消える）。
# 18km/h = 5.0m/s は最大を上回るので束縛しない。安全弁としてだけ残す。
GHOST_KMH=${GHOST_KMH:-18.0}
MIN_HZ=${MIN_HZ:-30.0}
DEADLINE=${DEADLINE:-1200} # ゴーストが遅いぶんレースが長い
SETTLE=${SETTLE:-20}
MANIFEST="output/duel3_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MANIFEST"
echo "manifest: $MANIFEST  (RACES=$RACES ゴースト${GHOST_KMH}km/h 線=$GHOST_LINE MIN_HZ=$MIN_HZ)"

# 6通りの配置。各制御器が各スロットにちょうど2回ずつ入る。
ARR=("mpc mppi ghost" "mppi mpc ghost" "mpc ghost mppi"
    "mppi ghost mpc" "ghost mpc mppi" "ghost mppi mpc")

race_one() { # $1 $2 $3 = 各スロットの中身
    local S=("$1" "$2" "$3")
    make down >/dev/null 2>&1
    sleep 3
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 \
        docker compose up -d simulator >/dev/null 2>&1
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
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
        -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    local line="$RUN"
    for p in 1 2 3; do
        local want="${S[$((p - 1))]}" lg="output/$RUN/d$p/autoware.log" a b actual hz res ok
        a=$(grep -c 'mppi_controller' "$lg" 2>/dev/null)
        a=${a:-0}
        b=$(grep -cE '\[mpc_controller' "$lg" 2>/dev/null)
        b=${b:-0}
        if [ "$want" = "ghost" ]; then
            actual=ghost
        elif [ "$a" -gt 0 ] && [ "$b" -eq 0 ]; then
            actual=mppi
        elif [ "$b" -gt 0 ] && [ "$a" -eq 0 ]; then
            actual=mpc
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
        ok=OK
        [ "$actual" != "$want" ] && ok='**MISMATCH**'
        # 妥当性ゲート ⚠️ いまは MPC 側にしか掛からない（MPPI は達成周期を出していない）
        if [ "$hz" != "NA" ] && awk "BEGIN{exit !($hz < $MIN_HZ)}"; then ok="$ok/**低周期${hz}Hz**"; fi
        line="$line\td$p:$want/$actual/$ok ${hz}Hz $res"
    done
    printf '%b\n' "$line" | tee -a "$MANIFEST"
}

for i in $(seq 1 "$RACES"); do
    cfg="${ARR[$(((i - 1) % 6))]}"
    echo "--- race $i/$RACES : $cfg ---"
    # shellcheck disable=SC2086
    race_one $cfg
done
echo "=== 完了 ==="
cat "$MANIFEST"
