#!/bin/bash

# 追い越し検証モード: 自車1台 + AWSIM の NPC ゴーカート N 台。
#
# なぜ dev3 では追い越しを検証できないのか:
#   make dev2..dev4 は同じ Autoware/MPC のクローンを N 台走らせる。全車が等しく速いので
#   誰も誰かを塞がず、実測でも FollowVehicleAction の作動回数は 0 だった
#   （2026-07-28 の 3台走行、ay_max 9.0 の 10 周で 3台とも 0 回）。
#   前に遅い車が居る状況が一度も発生しないため、追従→機会を待つ→抜く の経路が
#   まったくテストされない。
#
# 【重要・2026-07-28 実測】このモードは現状そのままでは使えない。
#   NPC カートは /v2x/vehicle_positions に載らない。AWSIM の V2X は Autoware が動かす
#   「本物の」車両だけを配信し、NpcGoKartDriver が走らせる NPC は対象外。実測では
#   publisher は1つ存在するのにメッセージが一切流れず（hz/echo ともに空）、
#   bt_navigator の他車検知（TTC警告/追従/追い越し）は 34分走って 0 件だった。
#   bt_navigator は V2X だけを頼りに他車を見ているため NPC は完全に不可視で、
#   自車はそのまま突っ込んでスタックを繰り返した（1周 151 秒）。
#   NPC を知覚するには --lidar を on にして LiDAR ベースの検知を足す必要がある。
#
# 追い越しを検証したいだけなら、V2X に載る「本物の車両」で速度差を作るほうが早く、
# 決勝の相手も Autoware 車両である以上そちらが本番条件にも忠実:
#   make dev3 で3台起動し、1台だけ v_max を落として「動く障害物」にする
#     docker exec -e ROS_DOMAIN_ID=1 1-autoware-1 bash -c \
#       'source /opt/ros/humble/setup.bash && ros2 param set /mpc_controller v_max 18.0'
#   v_max は動的パラメータなので走行中に変更でき、再起動もリビルドも要らない。
#
# 使い方:
#   make simulator-overtake        # AWSIM のみ（NPC 台数は既定 3）
#   make simulator-overtake 1      # NPC 1台
#   別ターミナルで ROS_DOMAIN_ID=1 の autoware を起動する
#     ROS_DOMAIN_ID=1 docker compose -p 1 up -d autoware

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

# NPC 台数: 第1引数（既定 3、AWSIM の上限は 3）
npcs="${1:-3}"

exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --venue citycircuit \
    --start-mode count \
    --start-count-seconds 5 \
    --vehicles 1 \
    --npcs "${npcs}" \
    --boosts 2 \
    --laps unlimited \
    --timeout 10000000.0 \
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
