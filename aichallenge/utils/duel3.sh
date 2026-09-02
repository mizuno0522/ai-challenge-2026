#!/bin/bash
# ★利用者の指示（2026-08-31 21:20）: **P1=TRIO・P2=T3 相当・P3=低速ゴースト**の 3 台で直接レースさせる。
#
# なぜこれが要るか:
#   - ghost（2 台）も 3 台混成（相手はクローンで速い）も、**「競争相手 2 台＋這う車 1 台」というクラウドの形**を
#     再現できていなかった。race132 の横向き停止はまさにその形で出た。
#   - 同じレースの中で 2 つの版を走らせるので、**交通の当たり外れが両者に等しくかかる＝対の比較**になり、
#     ±150 秒の雑音床の影響が大幅に小さくなる。
#
# 使い方: ORDER="ab ba ab ba" duel3.sh    （ab = P1 に A・P2 に B／ba = 入れ替え）
#   A 腕・B 腕は下の ARM_A / ARM_B を編集する。P3 は常にゴースト（記録線を一定速でなぞる実体）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1

# --- 腕の定義（env はコンテナごとに配る）---------------------------------
ARM_A=${ARM_A:-"MPPI_SMOOTH_WINDOW=9 MPPI_W_SDF=400.0 MPPI_SDF_MARGIN=1.3 MPPI_SDF_ROOM=1.0 MPPI_OBS_CAPSULE=true MPPI_OBS_IGNORE_BEHIND=3.0 MPPI_PASS_GATE=1.9 MPPI_A_MAX=2.0 MPPI_V_MAX=10.0 MPPI_RIVAL_BOUND=1.45 MPPI_OBS_LAT_MARGIN=1.0 MPPI_WALL_ABORT=0.25"}
# T3 相当（08-27 の版を env で再現）: 舵平滑 5・SDF 壁コスト無し・幅ゲート無し・カプセル無し・
#   幅 2.50・a_max 1.5・v_max 9.7222・畳み無し。⚠️ 08-27 以降の非 env のコード変更までは戻せない。
ARM_B=${ARM_B:-"MPPI_SMOOTH_WINDOW=5 MPPI_W_SDF=0.0 MPPI_SDF_ROOM=0.0 MPPI_OBS_CAPSULE=false MPPI_OBS_IGNORE_BEHIND=3.0 MPPI_PASS_GATE=2.50 MPPI_A_MAX=1.5 MPPI_V_MAX=9.7222 MPPI_RIVAL_BOUND=0.0 MPPI_OBS_LAT_MARGIN=0.35 MPPI_WALL_ABORT=0.0 MPPI_PASS_GATE_HOLD=false"}
GHOST=${GHOST:-ghost_race130_d3.csv}
VMAX=${VMAX:-10.0} # km/h。10 km/h = 2.78 m/s（クラウドの d3 は 2.40 m/s）
ORDER=${ORDER:-"ab ba"}
DEADLINE=${DEADLINE:-900}
MANIFEST=${MANIFEST:-output/duel3.manifest}
[ -f "$MANIFEST" ] || : >"$MANIFEST"
PPLIM=$(python3 -c "print($VMAX/3.6)")
echo "manifest: $MANIFEST  (ghost=$GHOST ${VMAX}km/h, ORDER=$ORDER)"

run_one() { # $1 = ab | ba
    local mode=$1 LD RUN start
    make down >/dev/null 2>&1
    for p in 1 2 3; do docker compose -p "$p" down --remove-orphans >/dev/null 2>&1; done
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    local e1 e2
    if [ "$mode" = "ab" ]; then
        e1="$ARM_A"
        e2="$ARM_B"
    else
        e1="$ARM_B"
        e2="$ARM_A"
    fi

    LOG_DIR=$LD SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086  # $e1/$e2 は「VAR=値 VAR=値…」の列＝意図的なワード分割（引用すると 1 つの代入に潰れて腕が壊れる）
    (env $e1 LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        env -u GHOST_RACELINE docker compose -p 1 up -d autoware) >/dev/null 2>&1
    # shellcheck disable=SC2086
    (env $e2 LOG_DIR="$LD" ROS_DOMAIN_ID=2 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        env -u GHOST_RACELINE docker compose -p 2 up -d autoware) >/dev/null 2>&1
    (env LOG_DIR="$LD" ROS_DOMAIN_ID=3 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_METHOD=pure_pursuit PP_TRAJECTORY=planned HYBRID_PP=false \
        USE_STUCK_RECOVERY=true USE_BT_NAVIGATOR=false USE_MPPI=false \
        GHOST_RACELINE="$GHOST" PP_HARD_SPEED_LIMIT="$PPLIM" \
        docker compose -p 3 up -d autoware) >/dev/null 2>&1
    sleep 25
    make awsim-request-start >/dev/null 2>&1

    start=$(date +%s)
    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep 10
    make down >/dev/null 2>&1
    # d1/d2 のどちらが A 腕かを添えて記録する
    local a_dom b_dom
    if [ "$mode" = "ab" ]; then
        a_dom=d1
        b_dom=d2
    else
        a_dom=d2
        b_dom=d1
    fi
    printf '%s\t%s\tA=%s\tB=%s\n' "$mode" "$RUN" "$a_dom" "$b_dom" >>"$MANIFEST"
    echo "  -> ${mode} ${RUN}  A=${a_dom} B=${b_dom}"
    python3 - "$RUN" "$a_dom" "$b_dom" <<'PY' 2>/dev/null || true
import json, sys, glob
run, a, b = sys.argv[1:4]
for v in ("d1", "d2", "d3"):
    f = glob.glob(f"output/{run}/{v}-result-details.json")
    if not f:
        continue
    j = json.load(open(f[0]))
    who = "A(=%s)" % a if v == a else ("B(=%s)" % b if v == b else "ghost")
    print(f"     {v} {who:10s} 周{j.get('lap_count')} 総秒 {j.get('total_lap_time',0):.1f} "
          f"罰 {j.get('penalty_count')}件/{j.get('penalty_total_seconds',0):.0f}秒")
PY
}

for m in $ORDER; do run_one "$m"; done
echo "duel3 done"
column -t -s$'\t' "$MANIFEST"
