#!/bin/bash
# §6.8 夜間検証の鎖 その 2（2026-09-19 23:30 に組み替え）。**直列**。順番＝明日の判断に効く順。
#   C  もう 1 段下の清走（W3 3.0/4.5・W2h 3.5/5.0）— 清走の計器で「実現横加速度 ≒ 名目 ay_max の 1.5 倍」と分かったため
#   S  止まった車が複数いる土俵（rain_stalled_cars.sh）— 回避の切り返しの横加速度は ay_max では抑えられない
#   Q5 4 台の交通（duel4・W3/W2/W1/DRY を 1 台ずつ・1 巡）
#   Q4 蛇行の備え（軽量版・舵モデルの遅れを外す）
#   X  X モードの代理（止めると脱出が発動するかの陽性対照）— 共有物は書き換えず scratchpad の override を被せる
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
S=${S:-/tmp/claude-1000/-home-mizuno-aichallenge-racingkart/852b28c0-fa3c-4e27-bd7a-1b26a21b7002/scratchpad}
F1="ESCAPE_REAR_GUARD=4.0 MPPI_WALL_CUT_PUSH=1.0"
W3="$F1 MPPI_AY_MAX=3.0 MPPI_V_MAX=4.5 MPPI_A_MAX=1.0 MPPI_BOUND_CLEAR=1.0"
W2H="$F1 MPPI_AY_MAX=3.5 MPPI_V_MAX=5.0 MPPI_A_MAX=1.0 MPPI_BOUND_CLEAR=1.0"
W2="$F1 MPPI_AY_MAX=4.0 MPPI_V_MAX=5.0 MPPI_A_MAX=1.0 MPPI_BOUND_CLEAR=1.0"
W1="$F1 MPPI_AY_MAX=5.0 MPPI_V_MAX=6.0 MPPI_A_MAX=1.2 MPPI_BOUND_CLEAR=1.0"
DRY="$F1"
say() { echo "[$(date +%H:%M:%S)] $*"; }

run_clean() { # $1 manifest $2 名前 $3 env $4 走行中の ros2 param set（空可） $5 compose の追加 -f（空可）
    local RUN LD start out extra=()
    [ -n "${5:-}" ] && extra=(-f docker-compose.yml -f "$5")
    make down >/dev/null 2>&1
    docker compose -p 1 down --remove-orphans >/dev/null 2>&1
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="eval" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086
    (env $3 LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        docker compose -p 1 "${extra[@]}" up -d autoware) >/dev/null 2>&1
    sleep 25
    if [ -n "${4:-}" ]; then
        for _try in 1 2 3 4; do
            out=$(docker exec 1-autoware-1 bash -c "source /aichallenge/workspace/install/setup.bash; export ROS_DOMAIN_ID=1; timeout 15 ros2 param set /mppi_controller $4" 2>&1 | tail -1)
            echo "  param set $4: $out"
            case "$out" in *successful*) break ;; esac
            sleep 8
        done
    fi
    make awsim-request-start >/dev/null 2>&1
    start=$(date +%s)
    while [ ! -f "output/${RUN}/result-summary.json" ] && [ $(($(date +%s) - start)) -lt 720 ]; do sleep 10; done
    sleep 10
    docker compose -p 1 "${extra[@]}" down --remove-orphans >/dev/null 2>&1
    make down >/dev/null 2>&1
    printf '%s\t%s\n' "$2" "$RUN" >>"$1"
    say "$2 -> $RUN"
}

if [ -z "${SKIP_C:-}" ]; then
say "C もう 1 段下の清走"
run_clean output/rain_verify_c.manifest W3 "$W3" "" ""
run_clean output/rain_verify_c.manifest W2h "$W2H" "" ""
run_clean output/rain_verify_c.manifest W3 "$W3" "" ""
say C_DONE
fi

say "S 止まった車が複数いる土俵"
EGO_ARMS="W3=$W3|W2=$W2|W1=$W1|DRY=$DRY" REPS=1 aichallenge/utils/rain_stalled_cars.sh
EGO_ARMS="W3=$W3|W2=$W2" REPS=1 aichallenge/utils/rain_stalled_cars.sh
say S_DONE

say "Q5 交通 duel4"
ARMS="W3=$W3|W2=$W2|W1=$W1|DRY=$DRY" ROUNDS=1 DEADLINE=900 MANIFEST=output/rain_verify_q5.manifest \
    aichallenge/utils/duel4.sh >output/rain_verify_q5.log 2>&1
say Q5_DONE

say "Q4 蛇行の備え（軽量版）"
TAU="MPPI_STEER_TAU=0.08"
run_clean output/rain_verify_q4.manifest "W1+tau" "$W1 $TAU" "" ""
run_clean output/rain_verify_q4.manifest "W2+tau" "$W2 $TAU" "" ""
run_clean output/rain_verify_q4.manifest "W1+tau+wcte100" "$W1 $TAU" "w_cte 100.0" ""
say RAIN_VERIFY_DONE

say "X モードの代理"
run_clean output/rain_verify_x.manifest "X_ay5_stop" "$F1 XMODE_EMU_AY=5.0 XMODE_EMU_STOP=60,4" "" "$S/xmode.override.yml"
run_clean output/rain_verify_x.manifest "X_ay5" "$F1 XMODE_EMU_AY=5.0" "" "$S/xmode.override.yml"
echo "[$(date +%H:%M:%S)] XMODE_DONE" >>output/rain_verify_x.log
say ALL_DONE
