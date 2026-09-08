#!/bin/bash
# 清走（1台・交通なし）で 2 腕を交互に走らせる ABBA ハーネス（2026-09-08・§98）。
#
# なぜ要るか: duel4 の総秒の対の差の sd は 13.29 秒で、48 レース走らせても 3.8 秒までしか
# 見えない。ペースの変更（ブースト・D4b・線）は 2-3 秒なので **duel4 では払えない**。
# 清走の雑音は ±1 秒（eval 131 本で 245-248 秒）なので、**各腕 8 本で 1.4 秒まで見える**。
#
# ⚠️ eval イメージは /aichallenge を焼き込んでいるので使わない。**通常の autoware サービス**
#    （共有チェックアウトをマウント）を SIM_MODE=eval（1台）で回す＝**ビルド不要**。
#
# 使い方: ARM_A="" ARM_B="BOOST_WINDOWS_OFF=1" ROUNDS=2 aichallenge/utils/clean_ab.sh
#   ⚠️ ROUNDS は **ABBA の巡回数**。ROUNDS=2 で **各腕 4 本ずつ・計 8 本**。
#      各腕 8 本（＝1.4 秒まで見える）にするには **ROUNDS=4**（計 16 本・約 1.3 h）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1

ARM_A=${ARM_A:-}
ARM_B=${ARM_B:-}
ROUNDS=${ROUNDS:-4}   # ABBA の巡回数。4 で各腕 8 本・計 16 本
MANIFEST=${MANIFEST:-output/clean_ab.manifest}
DEADLINE=${DEADLINE:-600}
echo "manifest: $MANIFEST  A='${ARM_A}'  B='${ARM_B}'  ABBA×${ROUNDS} 巡＝各腕 $((ROUNDS*2)) 本・計 $((ROUNDS*4)) 本"

run_one() { # $1 = arm 名, $2 = env 文字列
    local arm=$1 envs=$2 RUN LD start
    make down >/dev/null 2>&1
    docker compose -p 1 down --remove-orphans >/dev/null 2>&1
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="eval" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086  # 腕は「VAR=値 …」の列＝意図的な語分割
    (env $envs LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        docker compose -p 1 up -d autoware) >/dev/null 2>&1
    sleep 25
    make awsim-request-start >/dev/null 2>&1
    start=$(date +%s)
    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep 10
    make down >/dev/null 2>&1
    printf '%s\t%s\n' "$arm" "$RUN" >>"$MANIFEST"
    echo "  -> ${arm} ${RUN}"
}

# ABBA で並べる（枠の順序効果を相殺する）
for _ in $(seq 1 "$ROUNDS"); do
    run_one A "$ARM_A"
    run_one B "$ARM_B"
    run_one B "$ARM_B"
    run_one A "$ARM_A"
done
echo CLEAN_AB_DONE
