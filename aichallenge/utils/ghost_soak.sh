#!/usr/bin/env bash
# ゴースト相手（実体あり・低速の裾あり）で `ay_max` を ABBA する（2026-08-27）。
#
#   ORDER="new base base new" aichallenge/utils/ghost_soak.sh
#
# 【なぜクローンではだめか】ローカルの qualify は相手が Autoware のクローンで、
# **遅くならない**。追い越し中の v<3.5 は クローン 3.6% 対 ghost_race130_d3 32.8%
# ＝ クラウド 32.7%（[[local_harness_lacks_the_low_speed_tail]]）。クラウドで我々を
# 詰まらせている低速の裾がクローンには無い。
#
# 【なぜ replay_ab ではだめか】ゴースト再生（npz）は AWSIM 上に**実体を持たない**ので
# 接触・罰・壁が測れない（すり抜ける）。今夜の主指標は罰と壁なので使えない。
# `RIVAL_SIMPLE=true` は d2 を **pure_pursuit ＋ 記録された走行線 ＋ 速度上限**で
# 立ち上げるので、**実体を持ったまま遅い**相手になる。
#
# ⚠️ 2台構成。密度は qualify の3台/4台に劣る。両方を見ること。
set -u
cd "$(dirname "$0")/../.." || exit 1

ORDER=${ORDER:-"new base"}
# ⚠️ **拡張子まで書くこと。** `ghost_race130_d3` と書くと
#    simple_trajectory_generator が "File does not exist" で死に（exit -6）、
#    d2 は軌道を持たずグリッドから**一度も動かない**。ログを見ない限り
#    「遅い相手」ではなく「止まった車」を相手に測ってしまう。
#    2026-08-27 にこれで 8 本を無駄にした。
GHOST=${GHOST:-ghost_race130_d3.csv}
VMAX=${VMAX:-22.0}
DEADLINE=${DEADLINE:-780}
SETTLE=${SETTLE:-15}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/ghost_soak_${STAMP}.manifest"}
[ -f "$MANIFEST" ] || : >"$MANIFEST"
echo "manifest: $MANIFEST  (ghost=$GHOST vmax=$VMAX, ORDER=$ORDER)"

run_one() { # $1 = ラベル, $2 = ay_max
    local lab=$1 val=$2 RUN LOG start marker
    make down >/dev/null 2>&1
    sleep 8
    marker=$(mktemp)
    MPPI_AY_MAX="$val" make overtake-ab RIVAL_SIMPLE=true \
        "RIVAL_GHOST=${GHOST}" "RIVAL_VMAX=${VMAX}" >/dev/null 2>&1

    RUN=""
    start=$(date +%s)
    while [ -z "$RUN" ]; do
        RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
            -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
            -newer "$marker" -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
        [ $(($(date +%s) - start)) -gt 300 ] && break
        [ -z "$RUN" ] && sleep 10
    done
    rm -f "$marker"
    [ -z "$RUN" ] && {
        echo "  ⚠️ 走行ディレクトリなし"
        return
    }
    LOG="output/${RUN}/d1/autoware.log"

    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ -f "output/${RUN}/d1/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    local hz wall crash laps
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    read -r laps wall crash <<<"$(python3 -c "
import json,glob
f=glob.glob('output/${RUN}/d1-result-details.json')+glob.glob('output/${RUN}/d1/d1-result-details.json')
try:
    o=json.load(open(f[0])); bk=o.get('penalty_by_kind',{})
    print(o.get('lap_count',0), bk.get('wall',{}).get('count',0), bk.get('crash',{}).get('count',0))
except Exception:
    print(0,-1,-1)" 2>/dev/null)"
    # ★陽性対照: 相手が実際に走ったか。0周なら「遅い相手」を測れていない。
    local rlaps
    rlaps=$(python3 -c "
import json,glob
f=glob.glob('output/${RUN}/d2-result-details.json')
try: print(json.load(open(f[0])).get('lap_count',0))
except Exception: print(-1)" 2>/dev/null)
    rlaps=${rlaps:--1}
    printf '%s\t%s\tay=%s\thz=%s\tlaps=%s\twall=%s\tcrash=%s\trival=%s\n' \
        "$lab" "$RUN" "$val" "${hz:-?}" "${laps:-0}" "${wall:--1}" "${crash:--1}" \
        "$rlaps" >>"$MANIFEST"
    echo "  -> ${lab}(ay=${val})  ${RUN}  ${hz:-?}Hz  ${laps}周  壁${wall} 追突${crash}  相手${rlaps}周"
    if [ "$rlaps" -le 0 ] 2>/dev/null; then
        echo "     ⚠️ **相手が0周。ゴーストが動いていない**。この走行は使えない"
    fi
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は比較に使えない"
    fi
}

for lab in $ORDER; do
    case "$lab" in
    new) run_one new 15.0 ;;
    base) run_one base 11.5 ;;
    *)
        echo "不明: $lab"
        exit 2
        ;;
    esac
done
column -t -s$'\t' "$MANIFEST"
