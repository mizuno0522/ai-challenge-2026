#!/usr/bin/env bash
# 🧲pin の前方要求 と スタートブーストの前方ギャップ要求 の A/B。
#
#   base = 従来動作 (pin_require_ahead=false / start_boost_min_gap_m=0)
#   fix  = 今回の修正 (既定値のまま)
#
# 【同一ビルドで実行時パラメータだけ切り替える】ビルドを分けると「変更の効果」と
# 「ビルド間の差」が混ざる（[[overtake_ab_paired]] と同じ理由）。両パラメータは
# 2026-08-12 に動的化してある。
#
# 【交互に回す】base/fix/base/fix… ドリフトを両アームへ均等に配る
# （[[overnight_20260802_hybrid_rejected]] の昼夜差）。
#
# ⚠️ このハーネスで確実に再現するのは **スタートのブースト**（毎回グリッドから始まる）。
#    pin の方は「自車が詰まっている後ろへ相手が回り込む」必要があり毎回は起きない。
#    pin 側の主目的は「悪化していないこと」の確認である、と割り切って読むこと。
set -u
cd "$(dirname "$0")/../.." || exit 1

REPEATS=${REPEATS:-3}
RIVAL_VMAX=${RIVAL_VMAX:-14}
DEADLINE=${DEADLINE:-800}
SETTLE=${SETTLE:-20}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/pin_boost_ab_${STAMP}.manifest"}
: >"$MANIFEST"
echo "manifest: $MANIFEST  (REPEATS=$REPEATS RIVAL_VMAX=$RIVAL_VMAX)"

set_params() { # $1 = base|fix
    local want_pin want_gap
    if [ "$1" = "base" ]; then
        want_pin=false
        want_gap=0.0
    else
        want_pin=true
        want_gap=3.0
    fi
    CMD="until env ROS_DOMAIN_ID=1 ros2 param set /planning/scenario_planning/bt_navigator_node pin_require_ahead ${want_pin}; do sleep 3; done;
       until env ROS_DOMAIN_ID=1 ros2 param set /planning/scenario_planning/bt_navigator_node start_boost_min_gap_m ${want_gap}; do sleep 3; done" \
        timeout 180 docker compose run --rm --no-deps autoware-command >/dev/null 2>&1
}

run_one() { # $1 = base|fix
    local arm=$1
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
    set_params "$arm"
    start=$(date +%s)
    while true; do
        if [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null; then break; fi
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    local hz laps applied boost pin
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    laps=$(grep -c 'Lap [0-9] completed' "$LOG" 2>/dev/null || true)
    laps=${laps:-0}
    # ⚠️ grep -c は 0件のとき終了1 を返す。`|| echo 0` を足すと "0\n0" になり
    #    manifest に空行が混ざる（2026-08-12 に踏んだ）。`|| true` で数だけ取る。
    applied=$(grep -c 'param pin_require_ahead ->' "$LOG" 2>/dev/null || true)
    applied=${applied:-0}
    boost=$(grep -c 'Boost triggered' "$LOG" 2>/dev/null || true)
    boost=${boost:-0}
    pin=$(grep -c '他車に挟まれて動けない' "$LOG" 2>/dev/null || true)
    pin=${pin:-0}
    echo "${arm}	${RUN}	hz=${hz:-?}	laps=${laps}	param_applied=${applied}	boost=${boost}	pin=${pin}" >>"$MANIFEST"
    echo "  -> ${arm}  ${RUN}  ${hz:-?}Hz  ${laps}周  ブースト${boost}回  挟まれ${pin}回  paramログ${applied}"
    if [ "$applied" -eq 0 ]; then
        echo "     ⚠️ パラメータが適用されていない。この走行は A/B に使えない"
    fi
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は A/B に使えない"
    fi
}

for i in $(seq 1 "$REPEATS"); do
    echo "=== ペア $i/$REPEATS"
    run_one base
    run_one fix
done

echo
echo "=== 集計（遭遇単位）"
B=$(awk -F'\t' '$1=="base"{printf "output/%s ", $2}' "$MANIFEST")
F=$(awk -F'\t' '$1=="fix" {printf "output/%s ", $2}' "$MANIFEST")
# shellcheck disable=SC2086
python3 aichallenge/utils/encounter_report.py --ab base $B vs fix $F
echo
column -t -s$'\t' "$MANIFEST"
