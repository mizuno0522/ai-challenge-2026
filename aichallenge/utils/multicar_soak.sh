#!/usr/bin/env bash
# 3台/4台構成の soak（2026-08-27・`ay_max` 15.0 の投入前確認）。
#
#   CARS=3 ORDER="new base new base" aichallenge/utils/multicar_soak.sh
#
# 【なぜ A/B の形にするか】「問題ないか」は基準が無いと読めない。壁も接触も
# 交通の引き当てで大きく振れるので、同じビルドで `MPPI_AY_MAX` だけ入れ替える。
# new=15.0（提出予定）/ base=11.5（現行）。
#
# ⚠️ **制御周期を必ず見ること。** 3台を1台のPCで回すと 40Hz→13.6Hz まで落ちた実績が
#    あり（Makefile:104）、4台はさらに重い。**30Hz 未満の走行は比較に使えない。**
set -u
cd "$(dirname "$0")/../.." || exit 1

CARS=${CARS:-3}
ORDER=${ORDER:-"new base"}
DEADLINE=${DEADLINE:-900}
SETTLE=${SETTLE:-15}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/soak_${CARS}car_${STAMP}.manifest"}
[ -f "$MANIFEST" ] || : >"$MANIFEST"
echo "manifest: $MANIFEST  (CARS=$CARS, ORDER=$ORDER)"

run_one() { # $1 = ラベル, $2 = ay_max
    local lab=$1 val=$2 RUN LOG start marker
    make down >/dev/null 2>&1
    sleep 8
    marker=$(mktemp)   # 孤児ディレクトリを掴まないための目印（up より前に作る）
    # 腕の指定は `VAR=値` を ';' で並べた形（例 "MPPI_COMMIT_BAN=90-120;MPPI_COMMIT_BAN_RIVAL_MIN=0.0"）。
    # 値が数字だけなら従来どおり MPPI_AY_MAX として扱う（後方互換）。
    local envs=()
    if [ "$val" = "-" ]; then
        :                                   # 既定のまま（base 腕）
    elif [[ "$val" == *=* ]]; then
        local IFS=';'
        for kv in $val; do envs+=("$kv"); done
    else
        envs+=("MPPI_AY_MAX=$val")
    fi
    env "${envs[@]}" make qualify "CARS=${CARS}" "NPCS=${CARS}" >/dev/null 2>&1

    RUN=""; start=$(date +%s)
    while [ -z "$RUN" ]; do
        RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
            -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
            -newer "$marker" -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
        [ $(($(date +%s) - start)) -gt 300 ] && break
        [ -z "$RUN" ] && sleep 10
    done
    rm -f "$marker"
    if [ -z "$RUN" ]; then
        echo "  ⚠️ 走行ディレクトリが出来なかった"
        printf '%s\t?\tay=%s\thz=?\tlaps=?\n' "$lab" "$val" >>"$MANIFEST"; return
    fi
    LOG="output/${RUN}/d1/autoware.log"

    while true; do
        [ -f "output/${RUN}/d1/result-summary.json" ] && break
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    local hz laps pos
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    read -r laps pos <<<"$(python3 -c "
import json,glob
f=glob.glob('output/${RUN}/*result-summary.json')+glob.glob('output/${RUN}/d1/result-summary.json')
try:
    o=json.load(open(f[0]))
    v=[x for x in o['vehicles'] if x.get('vehicle_number')==1][0]
    print(v.get('lap_count',0), v.get('final_position','?'))
except Exception:
    print(0,'?')" 2>/dev/null)"
    # ★陽性対照: 禁止帯で見送った秒（全車の最大）。0 なら処置が発火していない。
    local ban
    ban=$(for dd in output/${RUN}/d*/autoware.log; do
            grep -ohE '禁止帯 [0-9.]+秒' "$dd" 2>/dev/null | grep -oE '[0-9.]+' | tail -1
          done | sort -g | tail -1)
    ban=${ban:-0}
    # ★畳み帯の陽性対照（🛑帯畳み の回数・全車の最大）
    local fold
    fold=$(for dd in output/${RUN}/d*/autoware.log; do
             grep -ohE '帯畳み [0-9]+回' "$dd" 2>/dev/null | grep -oE '[0-9]+' | tail -1
           done | sort -n | tail -1)
    fold=${fold:-0}
    # ★幅ゲート（pass_gate_hold）の陽性対照: solve 行の「継続落ち N回」
    local hold
    hold=$(for dd in output/${RUN}/d*/autoware.log; do
             grep -ohE '継続落ち [0-9]+回' "$dd" 2>/dev/null | grep -oE '[0-9]+' | tail -1
           done | sort -n | tail -1)
    hold=${hold:-0}
    # 陽性対照は処置ごとに列が違うので、いちばん大きい発火量を fold 欄に集約する
    #（禁止帯=秒 / 畳み帯=回 / 幅ゲート=回）。⚠️ 2026-08-28 に列を取り違えて8本捨てた。
    if [ "${hold:-0}" -gt "${fold:-0}" ] 2>/dev/null; then fold=$hold; fi
    printf '%s\t%s\tarm=%s\thz=%s\tlaps=%s\tpos=%s\tban=%s\tfold=%s\n' \
        "$lab" "$RUN" "$val" "${hz:-?}" "${laps:-0}" "${pos:-?}" "$ban" "$fold" >>"$MANIFEST"
    echo "  -> ${lab}  ${RUN}  ${hz:-?}Hz  ${laps}周  順位${pos}  禁止帯${ban}秒 帯畳み${fold}回"
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は比較に使えない（CPU 飽和）"
    fi
}

# ARMS="ラベル=env指定" を ';;' 区切りで並べる。ORDER はラベルの列。
#   ARMS='base=-;;ban30=MPPI_COMMIT_BAN=30-120;;ban90=MPPI_COMMIT_BAN=90-120;MPPI_COMMIT_BAN_RIVAL_MIN=0.0'
declare -A ARMDEF
if [ -n "${ARMS:-}" ]; then
    # ⚠️ 腕の区切りは '|'、腕の中の env 区切りは ';'。
    #    `IFS=';;'` は bash では**文字集合**なので ';' と同じになり、腕の定義が壊れる
    #    （ピアが 2026-08-28 に同型の不具合で3腕を完全同一にした）。
    IFS='|' read -ra _parts <<<"$ARMS"
    for part in "${_parts[@]}"; do
        [ -z "$part" ] && continue
        ARMDEF["${part%%=*}"]="${part#*=}"
    done
    echo "腕の定義:"
    for k in "${!ARMDEF[@]}"; do echo "  $k -> ${ARMDEF[$k]}"; done
else
    ARMDEF[new]=15.0; ARMDEF[base]=11.5
fi
for lab in $ORDER; do
    v="${ARMDEF[$lab]:-}"
    [ -z "$v" ] && { echo "不明な腕: $lab"; exit 2; }
    run_one "$lab" "$v"
done
column -t -s$'\t' "$MANIFEST"
