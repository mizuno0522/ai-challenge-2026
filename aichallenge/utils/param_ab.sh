#!/usr/bin/env bash
# bt_navigator の実行時パラメータ1つを A/B する汎用ハーネス。
#
#   aichallenge/utils/param_ab.sh <param> <off値> <on値> [ラベルoff] [ラベルon]
#   例: aichallenge/utils/param_ab.sh offset_yaw_margin_scale 0.0 1.0 noyaw yaw
#
# 【同一ビルドで実行時パラメータだけ切り替える】ビルドを分けると「変更の効果」と
# 「ビルド間の差」が混ざる。対象パラメータは動的コールバックに載っている必要がある
# （bt_navigator_node.cpp の on_set_parameters を参照）。
# 【交互に回す】off/on/off/on… ドリフトを両アームへ均等に配る。
# 判定は encounter_report.py（遭遇単位）。走行ごとに
#   ・パラメータが実際に適用されたか（`param <name> ->` のログ）
#   ・MPC 周期の中央値が 30Hz 以上か
# を確認し、満たさない走行は A/B に使わないこと。
set -u
cd "$(dirname "$0")/../.." || exit 1

PARAM=${1:?param 名を指定すること}
VAL_OFF=${2:?off 値}
VAL_ON=${3:?on 値}
LAB_OFF=${4:-off}
LAB_ON=${5:-on}

REPEATS=${REPEATS:-3}
RIVAL_VMAX=${RIVAL_VMAX:-14}
DEADLINE=${DEADLINE:-800}
SETTLE=${SETTLE:-20}
NODE=/planning/scenario_planning/bt_navigator_node
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/param_ab_${PARAM}_${STAMP}.manifest"}
: >"$MANIFEST"
echo "manifest: $MANIFEST  ($PARAM: $LAB_OFF=$VAL_OFF vs $LAB_ON=$VAL_ON, REPEATS=$REPEATS)"

run_one() { # $1 = ラベル, $2 = 値
    local lab=$1 val=$2
    make down >/dev/null 2>&1
    sleep 3
    HYBRID_PP=false USE_STUCK_RECOVERY=false USE_MPPI=false \
        make overtake-ab RIVAL_SIMPLE=true "RIVAL_VMAX=${RIVAL_VMAX}" >/dev/null 2>&1
    local RUN LOG start
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    CMD="until env ROS_DOMAIN_ID=1 ros2 param set ${NODE} ${PARAM} ${val}; do sleep 3; done" \
        timeout 180 docker compose run --rm --no-deps autoware-command >/dev/null 2>&1
    start=$(date +%s)
    while true; do
        if [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null; then break; fi
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    # ⚠️ grep -c は 0件で終了1 を返す。`|| echo 0` だと "0\n0" になり manifest に空行が
    #    混ざる（2026-08-12 に踏んだ）。`|| true` + 既定値で数だけ取る。
    local hz laps applied
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    laps=$(grep -c 'Lap [0-9] completed' "$LOG" 2>/dev/null || true)
    laps=${laps:-0}
    applied=$(grep -c "param ${PARAM} ->" "$LOG" 2>/dev/null || true)
    applied=${applied:-0}
    printf '%s\t%s\thz=%s\tlaps=%s\tapplied=%s\n' \
        "$lab" "$RUN" "${hz:-?}" "$laps" "$applied" >>"$MANIFEST"
    echo "  -> ${lab}  ${RUN}  ${hz:-?}Hz  ${laps}周  paramログ${applied}"
    [ "$applied" -eq 0 ] && echo "     ⚠️ パラメータ未適用。この走行は A/B に使えない"
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は A/B に使えない"
    fi
}

for i in $(seq 1 "$REPEATS"); do
    echo "=== ペア $i/$REPEATS"
    run_one "$LAB_OFF" "$VAL_OFF"
    run_one "$LAB_ON" "$VAL_ON"
done

echo
echo "=== 集計（遭遇単位）"
A=$(awk -F'\t' -v l="$LAB_OFF" '$1==l{printf "output/%s ", $2}' "$MANIFEST")
B=$(awk -F'\t' -v l="$LAB_ON" '$1==l{printf "output/%s ", $2}' "$MANIFEST")
# shellcheck disable=SC2086
python3 aichallenge/utils/encounter_report.py --ab "$LAB_OFF" $A vs "$LAB_ON" $B
echo
column -t -s$'\t' "$MANIFEST"
