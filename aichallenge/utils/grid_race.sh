#!/usr/bin/env bash
# **本番と同じグリッド**で走らせる。P1=我々(MPPI) / P2=対戦相手(MPC) / **P3=低速ゴースト固定**。
#
#   aichallenge/utils/grid_race.sh                     # 既定 4戦
#   RACES=6 SIDE_SWAP=true aichallenge/utils/grid_race.sh
#
# 【なぜスロットを巡回しないか・2026-08-23】
# 利用者より「**予選では低速車両は P3 固定**」。そして発進の失点は
# **グリッド配置に依存**する（クラウド run44 の実測）:
#     自車 e_y=-0.12（線上）／左壁 2.45m／右壁 4.75m
#     **d3 が真正面 Δs=+4.0m**／**d2 が右 e_y=-3.54 の Δs=+1.0m**
#     ＝「前を低速車・右を対戦相手・左が壁」の**箱**
# ゴーストを P1 に置くとこの箱が再現しないので、**発進の検証には使えない**。
# ⚠️ 曲率などコース全体に効く変更は `campaign3.sh`（スロット巡回）で測ること。
#    こちらは**発進とグリッド依存の機構**専用。
#
# 【判定指標・ピアの提案】件数を使わない:
#     ① 40秒地点の走行距離        run44 **87.5m** 対 良い回 215.5m / shibuya 213.4m
#     ② 初めて v>6 に達する時刻    run44 **39.1秒** 対 他 11-13秒
#     ③ 発進45秒の 1.39帯の秒数    run44 9.6秒 対 良かった run34 **0.4秒**
# ⚠️ `見送り[...]` の件数で判定しない。`[mppi] solve` は **4秒に1行**しか出ず、
#    件数が標本間隔に支配される（run44 の「停止中」は1件だが実時間は10.1秒）。
set -u
cd "$(dirname "$0")/../.." || exit 1
bash aichallenge/utils/run_preflight.sh || exit 1

RACES=${RACES:-4}
SIDE_SWAP=${SIDE_SWAP:-false} # side_swap_respects_rival
MAN="output/grid_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN  (RACES=$RACES SIDE_SWAP=$SIDE_SWAP)"

race() {
    local SW=$1
    docker ps -aq | xargs -r docker rm -f >/dev/null 2>&1
    make down >/dev/null 2>&1
    sleep 4
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # P1 = MPPI（我々）／P2 = MPC（対戦相手役）／P3 = 低速ゴースト（本番と同じ）
    LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_STACK=mppi MPPI_SIDE_SWAP_RESPECTS_RIVAL="$SW" env -u GHOST_RACELINE \
        docker compose -p 1 up -d autoware >/dev/null 2>&1
    LOG_DIR="$LD" ROS_DOMAIN_ID=2 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_STACK=mpc env -u GHOST_RACELINE \
        docker compose -p 2 up -d autoware >/dev/null 2>&1
    LOG_DIR="$LD" ROS_DOMAIN_ID=3 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_METHOD=pure_pursuit PP_TRAJECTORY=planned HYBRID_PP=false \
        USE_STUCK_RECOVERY=true USE_BT_NAVIGATOR=false USE_MPPI=false \
        GHOST_RACELINE=ghost_race130_d3.csv PP_HARD_SPEED_LIMIT=5.0 \
        docker compose -p 3 up -d autoware >/dev/null 2>&1
    sleep 5
    make awsim-request-start >/dev/null 2>&1
    local RUN start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9]*-[0-9]*' \
        -printf '%T@ %f\n' | sort -rn | head -1 | cut -d' ' -f2)
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt 1200 ] && break
        sleep 10
    done
    sleep 20
    make down >/dev/null 2>&1
    printf '%s\tswap=%s\n' "$RUN" "$SW" | tee -a "$MAN"
}

for i in $(seq 1 "$RACES"); do
    # ⚠️ ABBA: 奇数は OFF→ON、偶数は ON→OFF
    if [ $((i % 2)) -eq 1 ]; then
        race false
        race true
    else
        race true
        race false
    fi
done
echo "=== 完了 ==="
cat "$MAN"
