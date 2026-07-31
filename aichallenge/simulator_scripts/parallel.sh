#!/bin/bash
#
# 【--collisions off / --wall-recovery off から on へ・2026-07-30】
# 3台走らせながら車車間の当たり判定を切っていたため、接触が一度も発生せず、
# クラウド予選で毎回起きていた接触ペナルティ（速度が +1.39m/s に約10秒固定、
# 1回あたり再加速込みで18-40秒の損失）を手元で再現できなかった。
# クラウド予選そのものの再現は qualify.sh を使うこと（こちらは開発用の3台走行）。

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --camera off \
    --lidar off \
    --start-mode sync \
    --start-count-seconds 5 \
    --vehicles 3 \
    --npcs 0 \
    --boosts 2 \
    --laps 6 \
    --timeout 600.0 \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap on \
    --wall-recovery on \
    --ranking on \
    -screen-fullscreen 1 \
    -screen-width 1280 \
    -screen-height 720 \
    -screen-quality low \
    -window-mode borderless # Unity default arg

# Cameraを使う場合 : --camera cpu or gpu
# LiDARを使う場合 : --lidar cpu or gpu
# GPUがない場合 -headlessを末尾に追加
