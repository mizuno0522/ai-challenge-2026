#!/usr/bin/env bash
# MPC 対 MPPI の**一騎打ち**。同じレースの中で2台を並べて直接競争させる。
#
#   aichallenge/utils/mpc_vs_mppi_duel.sh          # 既定 8戦
#   RACES=2 aichallenge/utils/mpc_vs_mppi_duel.sh  # 配線確認用
#
# 【なぜ一騎打ちか・2026-08-22 利用者の指示】
# 別々の走行で比べる形（overtake-ab）は**走行間の分散に殺される**。ピアが処置ゼロで
# 6ペア走らせて σ_diff=0.444（隅p10）、0.15m の検出に 69ペア≒17時間。さらに
# **順序効果 +0.334m** まであった。
# 同じレースに両者を入れれば、**天候・グリッド・相手・CPU負荷が完全に共通**になり、
# 走行間分散が丸ごと消える。1戦が1標本ではなく、1戦が**対にした1標本**になる。
#
# 【グリッドを入れ替える】スタート位置は毎回同一で、先頭は速度ハンディを受ける
# （memory: leader_is_speed_handicapped）。**戦ごとにスロットを入れ替える**ことで
# グリッド位置の効果を両者へ均等に配る。
#
# 【相手の速度は絞らない】overtake-ab は d2 を 22km/h のロードブロックにするが、
# ここでは**両者とも素の設定**で走らせる。ハンディを付けたら一騎打ちにならない。
#
# 【操作チェック】走行ごとに、各スロットで意図した制御器が本当に起動したかを
# ログで照合する。config の echo は実効値ではない（今日 gain_var で実証）。
set -u
cd "$(dirname "$0")/../.." || exit 1
# ⚠️ 走行前チェック。居残りコンテナ・高負荷・既定値の不整合で止める（3回事故った）
bash aichallenge/utils/run_preflight.sh || exit 1

RACES=${RACES:-8}
DEADLINE=${DEADLINE:-900}
SETTLE=${SETTLE:-20}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST="output/duel_${STAMP}.manifest"
: >"$MANIFEST"
echo "manifest: $MANIFEST  (RACES=$RACES  スロット入替あり)"

race_one() { # $1 = slot1 の制御器, $2 = slot2 の制御器
    local s1=$1 s2=$2
    make down >/dev/null 2>&1
    sleep 3

    local LD
    LD="/output/$(date +%Y%m%d-%H%M%S)"
    LOG_DIR="$LD" SIM_MODE="qualify 2" ROS_DOMAIN_ID=0 \
        docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # スロットごとに **別の CONTROL_STACK** を渡す。compose は host env を読むので
    # 起動を分ければスロット別に指定できる。
    for p in 1 2; do
        local st=$s1
        [ "$p" = "2" ] && st=$s2
        LOG_DIR="$LD" ROS_DOMAIN_ID=$p RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
            CONTROL_STACK="$st" env -u GHOST_RACELINE \
            docker compose -p $p up -d autoware >/dev/null 2>&1
    done
    sleep 5
    make awsim-request-start >/dev/null 2>&1

    local RUN start
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
        -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
        -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    # ⚠️ **ログの `Lap N completed` は使えない**（2026-08-22 実測）。
    # あれを出すのは `mpc_controller.py:1433` **だけ**で、MPPI スタックは
    # mpc_controller を積まないので **構造的に一度も出さない**。
    # これで待つと MPPI 側は永久に成立せず毎戦 DEADLINE を焼き、laps=0 と記録される
    # ＝ **MPPI が自動的に全敗するハーネス**になる。実際に第1戦がそうなった
    # （公式JSONでは MPPI が 281.0秒・罰0 で **1位**だった）。
    # 正しい終了判定は AWSIM が書く `result-summary.json`（スタック非依存の公式記録）。
    start=$(date +%s)
    while true; do
        [ -s "output/$RUN/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    # ---- 走行ごとの操作チェック + 結果 ----
    local line="$RUN"
    for p in 1 2; do
        local want=$s1
        [ "$p" = "2" ] && want=$s2
        local lg="output/$RUN/d$p/autoware.log" a b actual laps
        a=$(grep -c 'mppi_controller' "$lg" 2>/dev/null)
        a=${a:-0}
        b=$(grep -cE '\[mpc_controller' "$lg" 2>/dev/null)
        b=${b:-0}
        if [ "$a" -gt 0 ] && [ "$b" -eq 0 ]; then
            actual=mppi
        elif [ "$b" -gt 0 ] && [ "$a" -eq 0 ]; then
            actual=mpc
        else actual="AMBIG($a/$b)"; fi
        # 周回・総秒・罰・順位は**公式JSON**から（vehicle_number N が slot N）
        laps=$(python3 -c "
import json
try:
    d=json.load(open('output/$RUN/result-summary.json'))
    v=[x for x in d['vehicles'] if x['vehicle_number']==$p][0]
    q=json.load(open('output/$RUN/d$p-result-details.json'))
    print('%d周/%.1f秒/罰%d/%d位'%(v['lap_count'],v['total_lap_time'],
                                   q.get('penalty_count',-1),v['final_position']))
except Exception: print('NA')" 2>/dev/null)
        local ok=OK
        [ "$actual" != "$want" ] && ok='**MISMATCH**'
        line="$line\td$p:$want/$actual/$ok $laps"
    done
    printf '%b\n' "$line" | tee -a "$MANIFEST"
}

for i in $(seq 1 "$RACES"); do
    echo "--- race $i/$RACES ---"
    if [ $((i % 2)) -eq 1 ]; then race_one mpc mppi; else race_one mppi mpc; fi
done
echo "=== 完了。MISMATCH の走行は解析から除外すること ==="
cat "$MANIFEST"
