#!/usr/bin/env bash
# install の per-file symlink が src の .py を全部覆っているか（既知の罠・2026-08-29）。
#
# colcon の symlink install は **ファイルごと**に張るので、**新規モジュールを足すと
# コンテナから見えない**。実害の記録: 新規 .py がコンテナに無くてノードが落ち、
# 0 周のまま 1 本を失った（adapt_k）。
#
#   aichallenge/utils/check_symlinks.sh           確認だけ
#   aichallenge/utils/check_symlinks.sh --fix     足りない分を張る
#
# ⚠️ リンク先は**コンテナ内の絶対パス**なので、ホストからは壊れリンクに見える。
#    存在確認は `-e` ではなく **`-L`** で行うこと（`-e` は全部「欠落」と誤検出する）。
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS="$ROOT/aichallenge/workspace"
PKG=multi_purpose_mpc_ros
SRC="$WS/src/aichallenge_submit/$PKG/$PKG"
DST="$WS/install/$PKG/local/lib/python3.10/dist-packages/$PKG"
CONTAINER="/aichallenge/workspace/src/aichallenge_submit/$PKG/$PKG"

[ -d "$DST" ] || { echo "install が無い（未ビルド）: $DST"; exit 0; }
miss=0
while IFS= read -r f; do
  rel="${f#$SRC/}"
  if [ ! -L "$DST/$rel" ]; then
    miss=$((miss+1))
    echo "★symlink 欠落: $rel"
    if [ "${1:-}" = "--fix" ]; then
      mkdir -p "$(dirname "$DST/$rel")"
      ln -sfn "$CONTAINER/$rel" "$DST/$rel"
      echo "   → 張った"
    fi
  fi
done < <(find "$SRC" -name '*.py' -not -path '*/__pycache__/*')
if [ $miss -eq 0 ]; then
  echo "✅ src の .py はすべて install に symlink がある"
elif [ "${1:-}" != "--fix" ]; then
  echo; echo "--fix を付けると張る"; exit 1
fi
