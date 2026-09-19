#!/bin/bash
# §6.8 止まった車が複数いる土俵（2026-09-19 夜・利用者の指摘「スタック車両が複数あると細かい回避でハンドリングが増え、
# 雨ではスリップしやすい。単独走行では現れないリスク」）。
# コードの事実: MPPI のロールアウトに横加速度の罰は無い。ay_max が効くのは参照線（と平行線）の目標速度だけ
# ＝ 回避の切り返しの横加速度は v^2・(回避軌道の曲率) で決まり、抑えているのは v_max のほう。
#   d1 = 自車（試す腕・最後尾）  d2 = 普通に走る相手（F1 出荷値）
#   d3 = スタート KILL_AT 秒後に Autoware を落とす（コース上で止まる車）  d4 = ポールで動かない車（v_max 0）
# 使い方: EGO_ARMS='W2=...|W1=...|DRY=...' REPS=2 aichallenge/utils/rain_stalled_cars.sh
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
F1="ESCAPE_REAR_GUARD=4.0 MPPI_WALL_CUT_PUSH=1.0"
IFS='|' read -ra _p <<<"${EGO_ARMS:?}"
REPS=${REPS:-2}
KILL_AT=${KILL_AT:-45}
DEADLINE=${DEADLINE:-560}
MANIFEST=${MANIFEST:-output/rain_verify_stalled.manifest}
say() { echo "[$(date +%H:%M:%S)] $*"; }

run_one() { # $1 名前 $2 自車の env
    local RUN LD start killed=0 slot p
    make down >/dev/null 2>&1
    for p in 1 2 3 4; do docker compose -p "$p" down --remove-orphans >/dev/null 2>&1; done
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="s2r-final 4" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    local envs=("$2" "$F1" "$F1" "$F1 MPPI_V_MAX=0.0")
    for slot in 1 2 3 4; do
        # shellcheck disable=SC2086  # 腕は「VAR=値 …」の列＝意図的な語分割
        (env -u GHOST_RACELINE ${envs[$((slot - 1))]} LOG_DIR="$LD" ROS_DOMAIN_ID=$slot RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
            docker compose -p "$slot" up -d autoware) >/dev/null 2>&1
    done
    sleep 25
    if ! docker compose ps --status running simulator 2>/dev/null | grep -q simulator; then
        say "!! AWSIM が起動していない。この 1 本は捨てる"
        make down >/dev/null 2>&1
        return
    fi
    timeout 120 make awsim-request-start >/dev/null 2>&1 || say "!! 開始要求がタイムアウト"
    start=$(date +%s)
    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        if [ $killed -eq 0 ] && [ $(($(date +%s) - start)) -ge "$KILL_AT" ]; then
            docker compose -p 3 stop -t 3 autoware >/dev/null 2>&1
            killed=1
            say "  d3 の Autoware を落とした"
        fi
        if ! docker compose ps --status running simulator 2>/dev/null | grep -q simulator; then
            say "!! AWSIM が落ちた"
            break
        fi
        sleep 5
    done
    sleep 10
    make down >/dev/null 2>&1
    for p in 1 2 3 4; do docker compose -p "$p" down --remove-orphans >/dev/null 2>&1; done
    printf '%s\t%s\n' "$1" "$RUN" >>"$MANIFEST"
    say "S $1 -> $RUN"
}

for _ in $(seq 1 "$REPS"); do
    for kv in "${_p[@]}"; do run_one "${kv%%=*}" "${kv#*=}"; done
done
say STALLED_DONE
