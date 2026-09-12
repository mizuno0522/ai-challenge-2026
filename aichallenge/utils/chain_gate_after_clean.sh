#!/bin/bash
# 段 2（duel4_d4b_clean 48 行）が終わってから gate_ab.sh（ABAB・4 本）。fl48 はやらない（利用者の順番: ゲート確認 → リリース）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
until [ "$(wc -l < output/duel4_d4b_clean.manifest 2>/dev/null || echo 0)" -ge 48 ] && ! pgrep -f "^/bin/bash aichallenge/utils/duel4.sh$" >/dev/null; do sleep 60; done
echo "clean48 done, starting gate A/B $(date +%H:%M)"; sleep 30
ROUNDS=2 aichallenge/utils/gate_ab.sh
echo "CHAIN_GATE_DONE $(date +%H:%M)"
