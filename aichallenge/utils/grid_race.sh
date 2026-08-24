#!/usr/bin/env bash
# **本番と同じグリッド**で走らせる。P1=我々(MPPI) / P2=対戦相手(MPC) / **P3=低速ゴースト固定**。
#
#   aichallenge/utils/grid_race.sh                     # 既定 4戦（側入れ替えの A/B）
#   RACES=6 aichallenge/utils/grid_race.sh
#   AB_VAR=MPPI_OVERLAP_HOLD AB_ON=3.0 AB_OFF=0.0 RACES=4 aichallenge/utils/grid_race.sh
#
# 【A/B する env は差し替えられる・2026-08-23】既定は `MPPI_SIDE_SWAP_RESPECTS_RIVAL`
# （true/false）だが、`AB_VAR`/`AB_ON`/`AB_OFF` で任意の env を ABBA で振れる。
# ⚠️ **腕の名前は manifest の2列目**（`BASE` / `AB_ON` の値）。`verdict.py` はここを読む。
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
# 【2つの env を同時に振る・2026-08-25】閾値のように**片方だけ動かすと効かない**
# （もう片方が止める）組がある。AB_VAR2 を指定すると腕ごとに2つ同時に切り替える。
# 例: AB_VAR=MPPI_R_SAFE_LAT AB_OFF=1.8 AB_ON=1.45 \
#     AB_VAR2=MPPI_PASS_CLEAR AB_OFF2=1.7 AB_ON2=1.45
AB_VAR2=${AB_VAR2:-}
AB_OFF2=${AB_OFF2:-}
AB_ON2=${AB_ON2:-}
AB_VAR=${AB_VAR:-MPPI_SIDE_SWAP_RESPECTS_RIVAL}
AB_OFF=${AB_OFF:-false}
AB_ON=${AB_ON:-true}
AB_LABEL=${AB_LABEL:-ON}   # manifest の腕名。BASE と対にする
MAN="output/grid_$(date +%Y%m%d-%H%M%S).manifest"
: >"$MAN"
echo "manifest: $MAN  (RACES=$RACES $AB_VAR: $AB_OFF vs $AB_ON)"

race() {
    local SW=$1 LBL=$2
    # 2つ目の env。腕は1つ目と必ず対応させる（BASE なら OFF2 / 処置なら ON2）。
    local SW2=""
    if [ -n "$AB_VAR2" ]; then
        if [ "$SW" = "$AB_ON" ]; then SW2="$AB_VAR2=$AB_ON2"; else SW2="$AB_VAR2=$AB_OFF2"; fi
    fi
    docker ps -aq | xargs -r docker rm -f >/dev/null 2>&1
    make down >/dev/null 2>&1
    sleep 4
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 3" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # P1 = MPPI（我々）／P2 = MPC（対戦相手役）／P3 = 低速ゴースト（本番と同じ）
    LOG_DIR="$LD" ROS_DOMAIN_ID=1 RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
        CONTROL_STACK=mppi env -u GHOST_RACELINE "$AB_VAR=$SW" ${SW2:+"$SW2"} \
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

    # ---- 1走行ぶんの健全性を manifest に残す（2026-08-23）----
    # ⚠️ A/B を**2回とも環境劣化で失った**（全走行 25.4-28.1Hz・周回1-2周）。
    #    そのときは走り終わってから気付いた。**行ごとに Hz と周回を残す**。
    local lg="output/$RUN/d1/autoware.log" hz laps
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$lg" 2>/dev/null | grep -oE '[0-9.]+' | sort -n |
        awk '{x[NR]=$1} END{if(NR)printf "%.1f",x[int((NR+1)/2)];else printf "NA"}')
    laps=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    print([x for x in d['vehicles'] if x['vehicle_number']==1][0]['lap_count'])
except Exception: print('NA')" 2>/dev/null)
    # ★陽性対照（2026-08-24）: 相手が本当に居たか。決定論ハーネスで**他車ゼロの12本**を
    #   無言で失った事故を受けて、実車バッチにも入れる（相手コンテナが落ちても気づけないため）。
    local nv
    nv=$(python3 -c "
from mcap.reader import make_reader
try:
    with open('output/$RUN/d1/rosbag2_autoware/rosbag2_autoware_0.mcap','rb') as f:
        s=make_reader(f).get_summary()
        ch={c.id:c.topic for c in s.channels.values()}
        print(sum(n for i,n in s.statistics.channel_message_counts.items()
                  if ch.get(i)=='/v2x/vehicle_positions'))
except Exception: print(-1)" 2>/dev/null)
    if [ "${nv:-0}" -le 0 ]; then
        printf '%s\t%s\t%sHz\t%s周\t❌他車ゼロ(v2x=%s)\n' "$RUN" "$LBL" "$hz" "$laps" "$nv" | tee -a "$MAN"
        echo "❌ 他車が1台も居ない（v2x=$nv）。相手が起動していない。中断する" >&2
        exit 1
    fi
    printf '%s\t%s\t%sHz\t%s周\tv2x=%s\n' "$RUN" "$LBL" "$hz" "$laps" "$nv" | tee -a "$MAN"
}

# 【単一腕モード・2026-08-24】A/B ではなく**同じ設定を N 本**走らせる。
# 影計測（指令を変えない計器）の被覆率を測るときに使う。腕名は AB_LABEL。
if [ "${AB_SINGLE:-false}" = "true" ]; then
    for i in $(seq 1 "$RACES"); do
        echo "--- $i/$RACES : $AB_VAR=$AB_ON ---"
        race "$AB_ON" "$AB_LABEL"
    done
    echo "=== 完了 ==="
    cat "$MAN"
    exit 0
fi

for i in $(seq 1 "$RACES"); do
    # ⚠️ ABBA: 奇数は OFF→ON、偶数は ON→OFF
    if [ $((i % 2)) -eq 1 ]; then
        race "$AB_OFF" BASE
        race "$AB_ON" "$AB_LABEL"
    else
        race "$AB_ON" "$AB_LABEL"
        race "$AB_OFF" BASE
    fi
done
echo "=== 完了 ==="
cat "$MAN"
