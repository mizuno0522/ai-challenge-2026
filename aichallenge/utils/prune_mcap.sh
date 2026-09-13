#!/bin/bash
# 走行データの mcap だけを落とす（結果 JSON・autoware.log・manifest は必ず残す）。
#   判定は結果 JSON と autoware.log で再現できる（[[output_dirs_vanish_archive_them]]）。
# 使い方: prune_mcap.sh [残す日数]        既定 2 日（＝今日と昨日の bag は残す）
#         DRY=1 prune_mcap.sh 2          消さずに対象と容量だけ出す
set -u
cd /home/mizuno/aichallenge-racingkart/output || exit 1
KEEP=${1:-2}; DRY=${DRY:-0}
CUT=$(date -d "-${KEEP} days" +%Y%m%d)
tot=0; n=0; dirs=0
for d in 2026[01][0-9][0-3][0-9]-*; do
  [ -d "$d" ] || continue
  [ "${d:0:8}" -lt "$CUT" ] || continue
  s=$(find "$d" -name "*.mcap" -printf "%s\n" 2>/dev/null | awk '{s+=$1} END{print s+0}')
  c=$(find "$d" -name "*.mcap" 2>/dev/null | wc -l)
  [ "$c" -gt 0 ] || continue
  tot=$((tot+s)); n=$((n+c)); dirs=$((dirs+1))
  [ "$DRY" = "1" ] || find "$d" -name "*.mcap" -delete 2>/dev/null
done
printf "%s: %s %d 本の走行から mcap %d ファイル・%.1f GB\n" \
  "$(date +%H:%M)" "$([ "$DRY" = 1 ] && echo 対象)$([ "$DRY" = 1 ] || echo 削除)" "$dirs" "$n" "$(echo "$tot" | awk '{print $1/1073741824}')"
df -h / | tail -1
