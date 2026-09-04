#!/bin/bash

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

# テスト指定: 第1引数（1/2/3 または all、既定 all = test1〜3 を順次実行）
test="${1:-all}"

# 【★結果を走行ごとに残す・2026-09-04】AWSIM の安全ゲートは `safety-gate-result.json` を
# **カレントディレクトリ**へ書く。ここは qualify.sh / s2r-final.sh と違って cd していなかったので、
# 走行のたびに /aichallenge 直下の同じファイルが上書きされ、**どの走行の結果か分からなかった**。
# （qualify.sh には 2026-07-31 に同じ理由で cd を入れてある。ゲート側が漏れていた。）
cd "${LOG_DIR:-/output}" || exit 1

exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --vehicles 1 \
    --safety-gate "${test}" \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap off \
    --ranking off \
    --camera off \
    --lidar "${GATE_LIDAR:-off}"

# Cameraを使う場合 : --camera cpu or gpu
# LiDARを使う場合 : --lidar cpu or gpu
# GPUがない場合 -headlessを末尾に追加
