#!/bin/bash
# ★オーバーテイクレーンの較正（2026-09-05・台帳 §58.3）。dev 相当＋レーン判定 on。
#
# 【なぜ要るか】BLOCK は実戦では 4/72 レースの稀事象＝結果 A/B では判定できない。
# 公式 FAQ の案内どおり dev でレーン判定を on にし、**場面を作って**測る:
#   d1 = 通常の速い車（ゾーンを 27km/h 超で通過するたびアタッカーになる）
#   d2 = MPPI_V_MAX を落とした遅い車（常に 27km/h 未満・毎周ゾーンに触れる）
# → hot 中に d2 が触れた瞬間 BLOCK（即発火型）＝ **発火位置がゾーンの境界**。
#    周回のたびに標本が増える。laps unlimited なのでレースの縛りなし。
# ⚠️ ranking off でも判定は動く（FAQ:「make dev で判定を試したい場合は on に書き換え」）。
#    結果 json が出ない場合は d2 の速度張り付き（≈1.39 が 20 秒）で検出する。
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0
vehicles="${1:-2}"
cd "${LOG_DIR:-/output}" || exit 1
exec $AWSIM_DIRECTORY/AWSIM.x86_64 \
    --venue citycircuit \
    --start-mode count \
    --start-count-seconds 5 \
    --vehicles "${vehicles}" \
    --npcs 0 \
    --boosts 2 \
    --laps unlimited \
    --timeout 10000000.0 \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap off \
    --wall-recovery off \
    --overtaking-lane on \
    --ranking off \
    --camera off \
    --lidar off \
    --target-fps 30
