#!/bin/bash
# 他チームの記録軌跡を相手にする土俵（②・2026-09-10 §102.37）。
#
# 自車 1 台だけを AWSIM に置き、相手は `v2x_ghost.py` が V2X に流し込む。
# ⚠️ **`--v2x off` が要**: AWSIM も V2X を出すので、両方が publish すると
#    我々の購読側に交互に届いてゴーストが点滅する（1 台構成では AWSIM 側は空配列）。
#
# ⚠️ この相手は**物理を持たない**（すり抜ける）。接触の罰は出ないので、
#    測れるのは「交通で失う時間」「抜けるか」まで。接触の土俵にはならない。
#
# 使い方（duel4 等からではなく専用ハーネスで）: SIM_MODE="ghost-race"
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0
cd "${LOG_DIR:-/output}" || exit 1
exec "$AWSIM_DIRECTORY/AWSIM.x86_64" \
    --venue citycircuit \
    --start-mode sync \
    --start-count-seconds "${START_COUNT:-10}" \
    --vehicles 1 \
    --npcs 0 \
    --boosts 2 \
    --laps "${LAPS:-6}" \
    --timeout "${RACE_TIMEOUT:-420}" \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap on \
    --wall-recovery off \
    --v2x off \
    --start-random off \
    --ranking on \
    --camera off \
    --lidar off \
    --target-fps 30 \
    -logFile "${LOG_DIR:-/output}/awsim_player.log"
