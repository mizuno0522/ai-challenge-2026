#!/usr/bin/env bash
# 追い越しの回帰スイート。クラウド実測のライバル速度から作った複数パターンを順に回す。
#
# 使い方:
#   aichallenge/utils/overtake_suite.sh              # 既定の4パターン
#   aichallenge/utils/overtake_suite.sh 8 16         # 速度を指定
#
# 【パターンの根拠・2026-07-31】クラウド予選 run 20260730-213455 の V2X から測った
# 実際のライバル平均速度は d2=15.2km/h / d3=7.8km/h だった（自車のクリーンなペースは
# 30km/h超）。つまり本番の相手は「自分より大幅に遅い車」であり、そこに引っかかることが
# そのまま敗因になる。8/12/16/22 km/h はこの実測レンジを挟むように選んである。
# 22km/h だけで測っていた間は「接触0件」に見えていたが、12km/h では接触5件・
# スタック192tick で崩れた（run 20260731-232249）。1パターンで合格としないこと。
#
# 合否は overtake_ab_report.py が出す。PASS の条件は
#   制御周期>=30Hz かつ 接触0件 かつ 車体が壁の内側に入った時間0% かつ スタック脱出0回
set -u
cd "$(dirname "$0")/../.." || exit 1

SPEEDS=("${@-}")
if [ -z "${SPEEDS[0]}" ]; then SPEEDS=(22 16 12 8); fi

# 1本あたりの上限[s]。6周 + 余裕。詰まると600sのタイムアウトまで走るのでそれ+α。
DEADLINE=780
SUMMARY=()

for v in "${SPEEDS[@]}"; do
    echo "############ RIVAL_VMAX=${v} km/h ############"
    make down >/dev/null 2>&1
    make overtake-ab "RIVAL_VMAX=${v}.0" >/dev/null 2>&1
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    echo "log: ${LOG}"

    start=$(date +%s)
    while true; do
        [ -f "$LOG" ] && grep -q 'Lap 6 completed' "$LOG" 2>/dev/null && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && {
            echo "(deadline)"
            break
        }
        sleep 15
    done
    sleep 20 # rosbag を閉じ切らせる
    make down >/dev/null 2>&1

    out=$(python3 aichallenge/utils/overtake_ab_report.py "output/${RUN}" 2>&1)
    echo "$out"
    SUMMARY+=("$(printf '%3s km/h  %-60s %s' "$v" \
        "$(echo "$out" | grep -oE '==> .*' | cut -c5-)" "$RUN")")
    echo
done

echo "================ まとめ ================"
printf '%s\n' "${SUMMARY[@]}"
