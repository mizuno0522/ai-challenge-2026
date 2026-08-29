#!/bin/bash
# スタック再現: 過去ログのスタック姿勢から発進する 1 台シナリオ（--scenario）。第1引数 = /aichallenge/stuck_scen/<name>.yaml の name
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0
name="${1:?scenario name}"
exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --scenario "/aichallenge/stuck_scen/${name}.yaml" \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap off \
    --ranking off \
    --camera off \
    --lidar off
