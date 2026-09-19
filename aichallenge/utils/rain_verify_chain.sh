#!/bin/bash
# §6.8 雨の実機決勝（9/20）の夜間検証の鎖（2026-09-19 夜）。**直列**に 3 つを回す（同時に走らせない）。
#   Q3 launch 経路: env を 1 つも渡さず、手入力カードの sed を当てた F1 の launch を eval イメージへ被せて走らせる
#                   ＝ 明日の「数字を打ち替えて再起動」が env 経由の煙試験と同じ挙動になるか（陽性対照＝ros2 param get）
#   Q4 蛇行の備え:  MPPI の舵モデルをわざと外して（プラントの遅れ 0.25 s に対しモデル 0.08 s／ゲイン ±）
#                   「速度を 1 段下げる」「走行中に w_cte 100」が効くかを見る
#   Q5 交通:        duel4 に W2/W1/W0/出荷値 を 1 台ずつ載せる（雨で全員が遅い＝明日に一番近い土俵）
# 使い方: aichallenge/utils/rain_verify_chain.sh   （前段の clean_ab が終わるのを log のマーカーで待つ。PID は待たない）
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
S=${S:-/tmp/claude-1000/-home-mizuno-aichallenge-racingkart/852b28c0-fa3c-4e27-bd7a-1b26a21b7002/scratchpad}
LAUNCH_REL=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml
F1="ESCAPE_REAR_GUARD=4.0 MPPI_WALL_CUT_PUSH=1.0"
W2="$F1 MPPI_AY_MAX=4.0 MPPI_V_MAX=5.0 MPPI_A_MAX=1.0 MPPI_BOUND_CLEAR=1.0"
W1="$F1 MPPI_AY_MAX=5.0 MPPI_V_MAX=6.0 MPPI_A_MAX=1.2 MPPI_BOUND_CLEAR=1.0"
W0="$F1 MPPI_AY_MAX=6.0 MPPI_V_MAX=6.5 MPPI_A_MAX=1.2 MPPI_BOUND_CLEAR=1.0"
DRY="$F1"
say() { echo "[$(date +%H:%M:%S)] $*"; }

# 前段（W0 の清走）が終わるまで待つ
until grep -q CLEAN_AB_DONE output/rain_smoke_0919_w0.log 2>/dev/null; do sleep 30; done
make down >/dev/null 2>&1; docker compose -p 1 down --remove-orphans >/dev/null 2>&1; sleep 10

# ---------- Q3 launch 経路（env なし） ----------
say "Q3 launch 経路"
git show F1_real_0912:$LAUNCH_REL >"$S/q3.launch.xml"
# 手入力カードと同じ sed を同じ順で: 出荷値 → W2 → W1
sed -i 's/MPPI_AY_MAX 11.5/MPPI_AY_MAX 4.0/; s/MPPI_V_MAX 10.0/MPPI_V_MAX 5.0/; s/MPPI_A_MAX 2.0/MPPI_A_MAX 1.0/; s/MPPI_BOUND_CLEAR 0.85/MPPI_BOUND_CLEAR 1.0/' "$S/q3.launch.xml"
sed -i 's/MPPI_AY_MAX 4.0/MPPI_AY_MAX 5.0/; s/MPPI_V_MAX 5.0/MPPI_V_MAX 6.0/; s/MPPI_A_MAX 1.0/MPPI_A_MAX 1.2/' "$S/q3.launch.xml"
grep -o 'MPPI_AY_MAX [0-9.]*\|MPPI_V_MAX [0-9.]*\|MPPI_A_MAX [0-9.]*\|MPPI_BOUND_CLEAR [0-9.]*\|ESCAPE_REAR_GUARD [0-9.]*\|MPPI_WALL_CUT_PUSH [0-9.]*' "$S/q3.launch.xml"
before=$(ls output | grep -E '^2026' | sort | tail -1)
docker rm -f rain_q3 >/dev/null 2>&1
docker run -d --name rain_q3 --privileged --network host -u "$(id -u):$(id -g)" \
    -e DISPLAY="${DISPLAY:-:0}" -v "$PWD/output":/output \
    -v "$PWD/vehicle/cyclonedds.xml":/opt/autoware/cyclonedds.xml \
    -v "$S/q3.launch.xml":/$LAUNCH_REL:ro \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev/dri:/dev/dri \
    -v "${XAUTHORITY:-/dev/null}":"${XAUTHORITY:-/dev/null}":rw \
    -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
    aichallenge-2025-eval bash -lc "exec /aichallenge/run_evaluation.bash" >/dev/null
sleep 90
say "Q3 陽性対照（env が 1 つも無いこと・実値）"
docker exec rain_q3 bash -c 'echo -n "MPPI_/ESCAPE_ の env 数: "; env | grep -c "^MPPI_\|^ESCAPE_"; source /aichallenge/workspace/install/setup.bash; export ROS_DOMAIN_ID=1; for p in ay_max v_max a_max track_bound_clearance escape_rear_guard_m wall_cut_push_sec; do echo -n "$p: "; timeout 10 ros2 param get /mppi_controller $p 2>&1 | tail -1; done'
start=$(date +%s)
while [ "$(docker ps -q -f name=rain_q3)" ] && [ $(($(date +%s) - start)) -lt 800 ]; do
    r=$(ls output | grep -E '^2026' | sort | tail -1)
    [ "$r" != "$before" ] && [ -f "output/$r/result-summary.json" ] && break
    sleep 15
done
sleep 10; docker rm -f rain_q3 >/dev/null 2>&1
r=$(ls output | grep -E '^2026' | sort | tail -1)
printf 'Q3_launch_W1\t%s\n' "$r" >>output/rain_verify_q3.manifest
say "Q3 -> $r"

# ---------- Q4 蛇行の備え（清走・モデルをわざと外す） ----------
run_clean() { # $1 名前  $2 env  $3 走行中に打つ ros2 param set（空なら打たない）
    local RUN LD start
    make down >/dev/null 2>&1; docker compose -p 1 down --remove-orphans >/dev/null 2>&1; sleep 8
    RUN=$(date +%Y%m%d-%H%M%S); LD="/output/${RUN}"; mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="eval" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086
    (env $2 LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        docker compose -p 1 up -d autoware) >/dev/null 2>&1
    sleep 25
    if [ -n "$3" ]; then
        for _try in 1 2 3 4; do
            out=$(docker exec 1-autoware-1 bash -c "source /aichallenge/workspace/install/setup.bash; export ROS_DOMAIN_ID=1; timeout 15 ros2 param set /mppi_controller $3" 2>&1 | tail -1)
            echo "  param set $3: $out"
            case "$out" in *successful*) break ;; esac
            sleep 8
        done
    fi
    make awsim-request-start >/dev/null 2>&1
    start=$(date +%s)
    while [ ! -f "output/${RUN}/result-summary.json" ] && [ $(($(date +%s) - start)) -lt 720 ]; do sleep 10; done
    sleep 10; make down >/dev/null 2>&1
    printf '%s\t%s\n' "$1" "$RUN" >>output/rain_verify_q4.manifest
    say "Q4 $1 -> $RUN"
}
say "Q4 蛇行の備え"
TAU="MPPI_STEER_TAU=0.08"        # モデルは「舵がすぐ効く」と思っている＝実機の遅れがモデルより大きい場合の代理
GHI="MPPI_STEER_GAIN=1.10"       # モデルは「舵がよく効く」と思っている＝実機の舵が効かない場合の代理
GLO="MPPI_STEER_GAIN=0.65"       # 逆（実機の舵が効きすぎる）
for rep in 1 2; do
    run_clean "DRY+tau"        "$DRY $TAU" ""
    run_clean "W1+tau"         "$W1 $TAU" ""
    run_clean "W1+tau+wcte100" "$W1 $TAU" "w_cte 100.0"
    run_clean "W2+tau"         "$W2 $TAU" ""
done
run_clean "W1+gainhi" "$W1 $GHI" ""
run_clean "W1+gainlo" "$W1 $GLO" ""
run_clean "W1+wcte100" "$W1" "w_cte 100.0"     # 外していないときに w_cte 100 が害にならないか

# ---------- Q5 交通（4 台・全員が雨の速さ＋出荷値 1 台） ----------
say "Q5 交通 duel4"
ARMS="W2=$W2|W1=$W1|W0=$W0|DRY=$DRY" ROUNDS=2 DEADLINE=900 MANIFEST=output/rain_verify_q5.manifest \
    aichallenge/utils/duel4.sh >output/rain_verify_q5.log 2>&1
say RAIN_VERIFY_DONE
