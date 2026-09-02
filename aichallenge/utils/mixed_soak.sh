#!/usr/bin/env bash
# **混成**の3台 qualify: d1（我々）だけ env を変え、d2/d3 は既定のまま走らせる。
#
#   ARMS='base=-|mixed=MPPI_AY_MAX=15.0' ORDER="base mixed mixed base ..." \
#     aichallenge/utils/mixed_soak.sh
#
# 【なぜ要るか・2026-08-29】`make qualify` は起動ループで **env を全車に配る**ので、
# 測っているのは「処置した集団 対 素の集団」であって「我々だけ処置・相手は不変」では
# ない。**クラウドは我々だけが変わる**。全車が速くなれば集団がばらけて事故が減る
# ——クラウドでは起きない効果——が差に混ざる。08-27 の3台 soak が `ay_max` 15.0 を
# 「-5.6秒」と出し、T4 として出荷してクラウドで 1勝3敗になったのはこれで説明できる。
#
# ★陽性対照: **d1 のヘアピン v だけが上がり、d2/d3 は変わらない**こと。
set -u
cd "$(dirname "$0")/../.." || exit 1

CARS=${CARS:-3}
ORDER=${ORDER:-"base mixed"}
DEADLINE=${DEADLINE:-900}
SETTLE=${SETTLE:-15}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/mixed_${STAMP}.manifest"}
[ -f "$MANIFEST" ] || : >"$MANIFEST"

declare -A ARMDEF
IFS='|' read -ra _p <<<"${ARMS:?ARMS を指定すること}"
for part in "${_p[@]}"; do [ -n "$part" ] && ARMDEF["${part%%=*}"]="${part#*=}"; done
echo "manifest: $MANIFEST  (CARS=$CARS)"
echo "腕の定義（**d1 だけに適用**）:"
for k in "${!ARMDEF[@]}"; do echo "  $k -> ${ARMDEF[$k]}"; done

run_one() {
    local lab=$1 val=$2 RUN LOG start marker
    make down >/dev/null 2>&1
    sleep 8
    marker=$(mktemp)
    # ⚠️ **LOG_DIR は1レースで1つ**。渡さないと各車が別々の走行ディレクトリを作り、
    #    d1 の結果が別の場所に出て「結果なし」になる（2026-08-29 に踏んだ）。
    #    Makefile は `LOG_DIR := /output/$(TIMESTAMP)` を全車に配っている。
    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify ${CARS}" ROS_DOMAIN_ID=0 \
        docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # ★ここが本体: p=1 にだけ腕の env を渡す
    local p envs
    for p in $(seq 1 "$CARS"); do
        envs=()
        if [ "$p" = "1" ] && [ "$val" != "-" ]; then
            local IFS=';'
            for kv in $val; do envs+=("$kv"); done
        fi
        env "${envs[@]}" LOG_DIR="$LD" ROS_DOMAIN_ID="$p" RECORD_ROSBAG=true \
            RUN_MODE=awsim-no-viz docker compose -p "$p" up -d autoware >/dev/null 2>&1
    done
    make awsim-request-start >/dev/null 2>&1

    RUN=$(basename "$LD") # LOG_DIR で決まるので探さない
    start=$(date +%s)
    rm -f "$marker"

    # ★陽性対照（決定的）: d1 と d2 のノードから ay_max を直接読む。
    # ⚠️ ヘアピン v での対照は3台の交通では清走の標本が 0-77 点しか取れず**機能しない**
    #    （2026-08-29 に確認）。パラメータを直接読むのが唯一確実。
    local ap1 ap2
    for _ in $(seq 1 10); do
        ap1=$(CMD="env ROS_DOMAIN_ID=1 ros2 param get /mppi_controller ${CTRL_PARAM:-ay_max}" \
            timeout 90 docker compose run --rm --no-deps autoware-command 2>/dev/null |
            grep -oE '[0-9]+\.[0-9]+|True|False' | tail -1)
        [ -n "$ap1" ] && break
        sleep 15
    done
    ap2=$(CMD="env ROS_DOMAIN_ID=2 ros2 param get /mppi_controller ${CTRL_PARAM:-ay_max}" \
        timeout 90 docker compose run --rm --no-deps autoware-command 2>/dev/null |
        grep -oE '[0-9]+\.[0-9]+|True|False' | tail -1)
    ap1=${ap1:-?}
    ap2=${ap2:-?}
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

    local hz tot
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    tot=$(python3 -c "
import json
try:
    o=json.load(open('output/${RUN}/d1-result-details.json'))
    print('%d %.1f'%(o.get('lap_count',0), o.get('total_lap_time',0)))
except Exception: print('0 0')" 2>/dev/null)
    printf '%s\t%s\tarm=%s\thz=%s\td1=%s\tay1=%s\tay2=%s\n' \
        "$lab" "$RUN" "$val" "${hz:-?}" "$tot" "$ap1" "$ap2" >>"$MANIFEST"
    echo "  -> ${lab}  ${RUN}  ${hz:-?}Hz  d1: ${tot}（周 総秒）  ay_max d1=${ap1} d2=${ap2}"
}

for lab in $ORDER; do
    v="${ARMDEF[$lab]-}"
    [ -z "$v" ] && {
        echo "不明な腕: $lab"
        exit 2
    }
    run_one "$lab" "$v"
done
column -t -s$'\t' "$MANIFEST"
