#!/bin/bash
# ★他チームの記録軌跡を相手にする 1 台 ABBA ハーネス（2026-09-11・§112）。clean_ab.sh の派生。
# 相手は v2x_ghost.py が V2X に流す（物理は無い＝接触の罰は出ない。測れるのは交通で失う時間まで）。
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
MANIFEST=${MANIFEST:-output/ghost_ab.manifest}
TRACK=${TRACK:-/aichallenge/utils/ghost_tracks/run107.npz}   # 相手役（他チームの記録軌跡）
DEADLINE=${DEADLINE:-600}
echo "manifest: $MANIFEST  A='${ARM_A}'  B='${ARM_B}'  ABBA×${ROUNDS} 巡＝各腕 $((ROUNDS*2)) 本・計 $((ROUNDS*4)) 本"

run_one() { # $1 = arm 名, $2 = env 文字列
    local arm=$1 envs=$2 RUN LD start
    make down >/dev/null 2>&1
    docker compose -p 1 down --remove-orphans >/dev/null 2>&1
    # ★`docker compose run` で起動したゴーストノードは down で消えない（09-11 に煙試験の残骸が
    #    次の本番と二重に publish していた）。名前で必ず消す。
    docker rm -f $(docker ps -aq --filter name=autoware-command-run) >/dev/null 2>&1
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="ghost-race" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086  # 腕は「VAR=値 …」の列＝意図的な語分割
    (env $envs LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        docker compose -p 1 up -d autoware) >/dev/null 2>&1
    sleep 20
    # ★相手役: 記録した他チームの軌跡を V2X に流す（--v2x off の AWSIM に対して単独 publisher）
    (CMD="source /opt/ros/humble/setup.bash; source /aichallenge/workspace/install/setup.bash; python3 /aichallenge/utils/v2x_ghost.py --track $TRACK" \
        ROS_DOMAIN_ID=1 docker compose -p 1 run -d --rm --no-deps autoware-command) >/dev/null 2>&1
    sleep 5
    timeout 20 make awsim-request-start >/dev/null 2>&1 || true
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
docker rm -f $(docker ps -aq --filter name=autoware-command-run) >/dev/null 2>&1
echo GHOST_AB_DONE
