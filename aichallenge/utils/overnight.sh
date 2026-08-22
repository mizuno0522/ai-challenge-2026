#!/usr/bin/env bash
# 一晩の検証（2026-08-22 夜）。**残件を順に潰す**。各段で判定基準を先に固定してある。
#
# 段1: ay_max のスイープ（単独走行・分散ほぼゼロなので各2本）
#      主指標 総秒 / **必須副指標 隅p10 と <0.15m 滞在率**
#      基準: 3台6戦の MPPI 実測 p10 **0.81-1.21** / <0.15m **0.6-2.4%**
#      ⚠️ 清走で速くなっても p10 がこの帯を割るなら**不採用**
# 段2: ablation（モデル負債が between の差を作るか・**MPPI を悪くする実験**）
#      steer_realize_gain=1.0 / steer_tau=0.0 ＝ MPC と同じアクチュエータ無しモデル
#      ★事前予測: 隅p10 が 0.8 → 0.5 付近へ**落ちる**。外れたら between でも支持されない
# 段3: 勝った ay_max で3台一騎打ち（罰が増えていないことの確認）
set -u
cd "$(dirname "$0")/../.." || exit 1
STAMP=$(date +%Y%m%d-%H%M%S)
MAN="output/overnight_${STAMP}.manifest"
: >"$MAN"
echo "manifest: $MAN"

solo() { # $1=ラベル $2..=env（"KEY=VAL" の並び）
    local label=$1
    shift
    local envs=("$@")
    make down >/dev/null 2>&1
    sleep 3
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 1" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    env "${envs[@]}" LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_STACK=mppi docker compose -p 1 up -d autoware >/dev/null 2>&1
    sleep 5
    make awsim-request-start >/dev/null 2>&1
    local RUN start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9]*-[0-9]*' -printf '%T@ %f\n' |
        sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt 700 ] && break
        sleep 10
    done
    sleep 15
    make down >/dev/null 2>&1
    # 操作チェック: 実効値がログに出ているか（config echo は実効値でない）
    local eff
    eff=$(grep -hoE "ay_max[= ]+[0-9.]+" "output/$RUN/d1/autoware.log" 2>/dev/null | tail -1)
    local res
    res=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json')); v=d['vehicles'][0]
    print('%d周/%.1f秒/最速%.1f'%(v['lap_count'],v['total_lap_time'],v['min_lap_time']))
except Exception: print('NA')" 2>/dev/null)
    printf '%s\t%s\t%s\t%s\t%s\n' "$RUN" "$label" "${envs[*]}" "$res" "$eff" | tee -a "$MAN"
}

echo "=== 段0: 舵レート制限（利用者の「ふらつき」観察の処置）==="
# 実測: MPPI の舵変化率 p90 **2.33rad/s** が AWSIM の物理上限 **1.40rad/s** を超えている。
# ゲイン(0.844)と遅れ(τ0.25)はロールアウトに入れたのに**レートだけ入れていなかった**。
# ⚠️ 判定は「滑らかになったか」ではなく **隅p10・追従誤差・総秒が悪化していないか**。
#    滑らかにするだけなら sigma_steer を下げれば済むが、それは探索を殺す。
for rl in 0.0 1.0 1.4; do
    solo "rate${rl}" "MPPI_STEER_RATE_MAX=$rl"
    solo "rate${rl}" "MPPI_STEER_RATE_MAX=$rl"
done

echo "=== 段1: ay_max スイープ（各2本） ==="
for ay in 11.5 15.0 16.0; do
    solo "ay${ay}" "MPPI_AY_MAX=$ay"
    solo "ay${ay}" "MPPI_AY_MAX=$ay"
done
echo "=== 段2: ablation（アクチュエータ無しモデル・各2本） ==="
solo "ablation" "MPPI_AY_MAX=11.5" "MPPI_STEER_GAIN=1.0" "MPPI_STEER_TAU=0.0"
solo "ablation" "MPPI_AY_MAX=11.5" "MPPI_STEER_GAIN=1.0" "MPPI_STEER_TAU=0.0"
echo "=== 完了 ==="
cat "$MAN"
