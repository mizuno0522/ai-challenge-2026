#!/usr/bin/env bash
# 進行中の検証を1画面にまとめる。scratchpad の各ログと output/ を突き合わせる。
#
# 使い方: aichallenge/utils/verify_status.sh [scratchpad_dir]
#
# 各版の意味は VERSIONS に書いてある。ペナルティは公式の d1-result-details.json 由来。
set -u
S=${1:-/tmp/claude-1000/-home-mizuno-aichallenge-racingkart/8bfa3c4c-710c-4cef-a35b-801feab1c0c4/scratchpad}
cd "$(dirname "$0")/../.." || exit 1

declare -A VERSIONS=(
    [suite_baseline]="基準 (変更なし・4速度混在)"
    [start_runs]="A スタート窓60m"
    [b_runs]="B  +封鎖の横位置チェック"
    [c_runs]="C  +着手条件を相対速度基準"
    [d_runs]="D  +計装/しきい値2.8(不採用)"
    [e_runs]="E  +追従もスタート窓/hold5"
)
ORDER="suite_baseline start_runs b_runs c_runs d_runs e_runs"

printf '%-30s %-8s %-26s %-10s %s\n' "版" "本数" "ペナルティ(公式)" "中央値" "0->8m/s"
printf '%s\n' "--------------------------------------------------------------------------------------------"
for key in $ORDER; do
    f="$S/${key}.log"
    [ -f "$f" ] || continue
    pens=$(grep -oE 'ペナルティ [0-9]+ 件' "$f" | grep -oE '[0-9]+' | tr '\n' ' ')
    starts=$(grep -oE '0->8m/s 到達 [0-9.]+s' "$f" | sed 's/.*到達 //;s/s$//' | tr '\n' ' ')
    n=$(echo "$pens" | wc -w)
    med=$(echo "$pens" | tr ' ' '\n' | grep -v '^$' | sort -n | awk '{a[NR]=$1} END{if(NR)print (NR%2)?a[(NR+1)/2]:(a[NR/2]+a[NR/2+1])/2}')
    printf '%-30s %-8s %-26s %-10s %s\n' "${VERSIONS[$key]}" "${n}" "${pens:-(測定中)}" "${med:-—}" "${starts:-—}"
done

echo
echo "--- いま動いているもの ---"
if [ "$(docker ps -q | wc -l)" -gt 0 ]; then
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    laps=$(grep -cE 'Lap [0-9] completed' "$LOG" 2>/dev/null | head -1)
    laps=${laps:-0}
    echo "  走行中: $RUN  (${laps}/6 周)"
    [ -f "$LOG" ] && grep -oE '🔎 着手見送り: [^(]*' "$LOG" 2>/dev/null | sort | uniq -c | sort -rn | head -4 | sed 's/^/    /'
else
    echo "  (走行なし)"
fi
echo
echo "--- 合格基準 ---"
echo "  制御周期 >= 30Hz / ペナルティ中央値 <= 7 (基準は5,6,7で中央値6) / 0->8m/s が 22.9s より速い"
