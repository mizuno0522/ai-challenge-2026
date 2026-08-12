#!/usr/bin/env bash
# 提出用 tar を作る。生成物（__pycache__ / .pytest_cache / *.pyc など）を除外する。
#
# 【なぜスクリプトにしたか・2026-08-12】
# 手で tar を切っていたため、pytest や isolated harness を走らせた副産物が
# そのまま提出物に混入していた（22:59 の tar に __pycache__ 4箇所 +
# .pytest_cache、計21ファイル・182KB）。実害は無いが提出物には不要。
#
# 使い方:
#   ./make_submit_tar.sh                      # submit/aichallenge_submit.tar.gz へ
#   ./make_submit_tar.sh submit/foo.tar.gz    # 出力先を指定
#
# 作ったあと eval で確かめるには **必ずイメージを焼き直すこと**:
#   ./docker_build.sh eval                    # 既定で submit/aichallenge_submit.tar.gz を焼く
#   ./docker_build.sh eval --submit submit/foo.tar.gz
# eval だけは作業ツリーをマウントしない（memory: make_eval_runs_a_baked_image）。

set -euo pipefail
cd "$(dirname "$0")"

SRC_DIR="aichallenge/workspace/src"
PKG="aichallenge_submit"
OUT="${1:-submit/aichallenge_submit.tar.gz}"

if [ ! -d "${SRC_DIR}/${PKG}" ]; then
    echo "[ERROR] not found: ${SRC_DIR}/${PKG}" >&2
    exit 1
fi

mkdir -p "$(dirname "$OUT")"

# 既存を退避（上書き事故を防ぐ）
if [ -f "$OUT" ]; then
    BAK="${OUT%.tar.gz}_prev_$(date +%Y%m%d-%H%M%S).tar.gz"
    cp -p "$OUT" "$BAK"
    echo "[INFO] 既存を退避: $BAK"
fi

tar czf "$OUT" -C "$SRC_DIR" \
    --exclude='__pycache__' \
    --exclude='.pytest_cache' \
    --exclude='*.pyc' \
    --exclude='*.pyo' \
    --exclude='.mypy_cache' \
    --exclude='.ruff_cache' \
    --exclude='*.swp' \
    --exclude='.DS_Store' \
    "$PKG"

echo "[INFO] 作成: $OUT ($(du -h "$OUT" | cut -f1))"

# 検証: 生成物が本当に落ちているか
LEFT=$(tar tzf "$OUT" | grep -cE '__pycache__|\.pytest_cache|\.pyc$' || true)
if [ "$LEFT" -ne 0 ]; then
    echo "[ERROR] 生成物が $LEFT 件 残っている" >&2
    exit 1
fi
echo "[OK] 生成物の混入なし / 収録 $(tar tzf "$OUT" | grep -c . ) エントリ"
