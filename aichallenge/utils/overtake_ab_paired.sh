#!/usr/bin/env bash
# 追い越し方式の対比較。同じビルドのまま use_planned_pass を切り替えて交互に走らせる。
#
# 使い方:
#   aichallenge/utils/overtake_ab_paired.sh 16 12        # 速度を指定
#   REPEATS=3 aichallenge/utils/overtake_ab_paired.sh 16 # 繰り返し数を指定
#
# 【なぜ対にするか・2026-08-01】同一条件でも走行ごとにばらつく。実測で 16km/h の
# ペナルティは 5/6/7件、22km/h は 0/0/1/2件。1回ずつの比較では数件の差を判別できない。
# ビルドを分けると「変更の効果」と「ビルド間の差」が混ざるので、実行時パラメータで
# 切り替えて同じ条件の対にする。
#
# off = 従来方式（その場の幾何で着手を判断）
# on  = 記録したライバルのプロファイルから先に地点を決める方式
set -u
cd "$(dirname "$0")/../.." || exit 1

SPEEDS=("${@:-16}")
REPEATS=${REPEATS:-3}
DEADLINE=780

run_one() { # $1=speed  $2=on|off
    local v=$1 mode=$2
    make down >/dev/null 2>&1
    make overtake-ab "RIVAL_VMAX=${v}.0" >/dev/null 2>&1
    local RUN
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    local LOG="output/${RUN}/d1/autoware.log"
    # d1 の bt_navigator へ実行時パラメータを流し込む（d1 は ROS_DOMAIN_ID=1）
    local want="false"
    [ "$mode" = "on" ] && want="true"
    CMD="until env ROS_DOMAIN_ID=1 ros2 param set /planning/scenario_planning/bt_navigator_node use_planned_pass ${want}; do sleep 3; done" \
        timeout 120 docker compose run --rm --no-deps autoware-command >/dev/null 2>&1

    local start
    start=$(date +%s)
    while true; do
        [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep 20
    make down >/dev/null 2>&1
    local out
    out=$(python3 aichallenge/utils/overtake_ab_report.py "output/${RUN}" 2>&1)
    local applied
    applied=$(grep -c 'use_planned_pass -> ' "$LOG" 2>/dev/null || echo 0)
    echo "$out"
    echo "   (use_planned_pass=${want}, 適用ログ ${applied} 回)"
    printf '%3s km/h  %-4s  %-52s %s\n' "$v" "$mode" \
        "$(echo "$out" | grep -oE '==> .*' | cut -c5-)" "$RUN" >>"$SUMMARY_FILE"
}

SUMMARY_FILE=$(mktemp)
for v in "${SPEEDS[@]}"; do
    for i in $(seq 1 "$REPEATS"); do
        echo "######## ${v} km/h  対 ${i}/${REPEATS} : off ########"
        run_one "$v" off
        echo "######## ${v} km/h  対 ${i}/${REPEATS} : on  ########"
        run_one "$v" on
    done
done

echo "================ まとめ ================"
cat "$SUMMARY_FILE"
rm -f "$SUMMARY_FILE"
