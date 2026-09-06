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

# 【★台数はクラウド Practice に合わせて 4 が既定・2026-09-07 §75】
# scenario1/2/4/5/6 は vehicles "2"-"4"（停止車・障害物）を定義しており、1 台で走らせると
# それらがシーン既定の駐機位置 (89628-89633, 43128-43136) に残って test5 の経路を塞ぐ
# （クラウドの test1 で相手が scenario 位置に居ることは P1 の ACC 停止 2.95 m で実測済み）。
exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --vehicles "${GATE_VEHICLES:-4}" \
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
