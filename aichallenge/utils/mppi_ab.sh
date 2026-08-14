#!/usr/bin/env bash
# MPPI の A/B を2台ハーネスで交互に回す。判定は encounter_report.py（遭遇単位）。
#
# 使い方:
#   aichallenge/utils/mppi_ab.sh                 # 既定 3ペア = 6走行
#   REPEATS=1 aichallenge/utils/mppi_ab.sh       # 1ペアだけ（配線確認用）
#   RIVAL_VMAX=14 REPEATS=4 aichallenge/utils/mppi_ab.sh
#
# 【なぜ交互か・2026-08-12】memory: overnight_20260802_hybrid_rejected のとおり、
# 同一設定でも時間帯が違うと基準そのものが動く（4/3/5 vs 8/10/8）。
# 「基準を3本 → 試験を3本」の順で回すと、時間差の効果が全部 MPPI の効果に化ける。
# base/mppi/base/mppi… と交互にして、ドリフトを両アームへ均等に配る。
#
# 【なぜレース単位で数えないか】memory: two_car_harness_variance_invalidates_n1。
# 周回・v<0.5・総秒数は「一度捕まったか」で二値に振れる。遭遇を標本にすると
# 1本から7〜12標本取れる。集計は encounter_report.py が行う。
#
# 【USE_MPPI は実行時パラメータではない】docker-compose の環境変数なので
# ros2 param set では切り替わらない。アームごとにコンテナを立て直すしかない。
set -u
cd "$(dirname "$0")/../.." || exit 1

REPEATS=${REPEATS:-3}
RIVAL_VMAX=${RIVAL_VMAX:-14}
DEADLINE=${DEADLINE:-800} # [s] Lap6 を待つ上限
SETTLE=${SETTLE:-20}      # [s] 走行後に bag を閉じるまでの待ち

STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/mppi_ab_${STAMP}.manifest"}
: >"$MANIFEST"
echo "manifest: $MANIFEST  (REPEATS=$REPEATS RIVAL_VMAX=$RIVAL_VMAX)"

run_one() { # $1 = false|true (USE_MPPI)
    local mppi=$1
    make down >/dev/null 2>&1
    sleep 3
    USE_MPPI="$mppi" HYBRID_PP=false USE_STUCK_RECOVERY=false \
        make overtake-ab RIVAL_SIMPLE=true "RIVAL_VMAX=${RIVAL_VMAX}" >/dev/null 2>&1

    local RUN LOG start
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    start=$(date +%s)
    while true; do
        if [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null; then break; fi
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    # 妥当性ゲート: セレクタ構成では race_report の周期は当てにならないので
    # mpc_controller 自身の `Ave: NN.NN Hz` を見る（memory: control_rate_gate_is_blind_with_selector）。
    local hz laps
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    laps=$(grep -c 'Lap [0-9] completed' "$LOG" 2>/dev/null || echo 0)
    echo "${mppi}	${RUN}	hz=${hz:-?}	laps=${laps}	$(($(date +%s) - start))s" >>"$MANIFEST"
    echo "  -> USE_MPPI=${mppi}  ${RUN}  MPC中央 ${hz:-?}Hz  ${laps}周"
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は A/B に使えない（memory: control_rate_is_the_hidden_variable）"
    fi
}

for i in $(seq 1 "$REPEATS"); do
    echo "=== ペア $i/$REPEATS"
    run_one false
    run_one true
done

echo
echo "=== 集計（遭遇単位）"
BASE=$(awk -F'\t' '$1=="false"{printf "output/%s ", $2}' "$MANIFEST")
MPPI=$(awk -F'\t' '$1=="true" {printf "output/%s ", $2}' "$MANIFEST")
# shellcheck disable=SC2086
python3 aichallenge/utils/encounter_report.py --ab --list base $BASE vs mppi $MPPI
echo
echo "manifest: $MANIFEST"
