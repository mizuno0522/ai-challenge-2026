#!/bin/bash
# 追い越しマイクロ土俵: --scenario で自車を線上に置き、相手は V2X ゴースト（--v2x off）。1 試行 40-60 秒。
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0
name="${1:?scenario name}"
cd "${LOG_DIR:-/output}" || exit 1
exec "$AWSIM_DIRECTORY/AWSIM.x86_64" \
    --scenario "/aichallenge/stuck_scen/${name}.yaml" \
    --start-mode count --start-count-seconds 3 \
    --steer-source ackermann --sound off --collisions on --handicap off --ranking off \
    --wall-recovery "${WALL_RECOVERY:-off}" \
    --v2x off --camera off --lidar off --target-fps 30 \
    -logFile "${LOG_DIR:-/output}/awsim_player.log"
