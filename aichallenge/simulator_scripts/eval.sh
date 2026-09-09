#!/bin/bash

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

# 【★結果を走行ごとに残す・2026-09-09】AWSIM は `result-summary.json` /
# `d*-result-details.json` を**カレントディレクトリ**へ書く。ここに cd が無かったので
# 結果が /aichallenge 直下へ落ち、LOG_DIR には出なかった。
# 実害: `clean_ab.sh` は `output/<RUN>/result-summary.json` を待つので**毎回 DEADLINE(600s)
# を使い切り**（実際の走行は 241 秒で完走していた）、しかも全走行が同じファイルを
# 上書きするので**16 本走らせても 1 本ぶんしか残らない**。
# ⚠️ `qualify.sh` は 07-31 に、`gate.sh` は 09-04 に同じ理由で cd を入れてある。
#    `eval.sh` だけ 3 度目の取りこぼしだった。
cd "${LOG_DIR:-/output}" || exit 1

exec "$AWSIM_DIRECTORY/AWSIM.x86_64" \
    --venue citycircuit \
    --start-mode sync \
    --start-count-seconds 5 \
    --vehicles 1 \
    --npcs 0 \
    --boosts 2 \
    --laps 6 \
    --timeout 600 \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap off \
    --wall-recovery off \
    --ranking off \
    --camera off \
    --lidar off

# Cameraを使う場合 : --camera cpu or gpu
# LiDARを使う場合 : --lidar cpu or gpu
# GPUがない場合 -headlessを末尾に追加
