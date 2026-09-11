#!/bin/bash
# 09-11 夜の連結: ②マイクロ土俵 24 試行 → §118 荒らし 4 台 32 レース（gate_only）。
# PID を待たず 1 スクリプトで直列にする（[[never_wait_on_a_pid]]）。進捗はマニフェスト行数で読む:
#   output/pass_micro.manifest（24 行で②完了）→ output/duel4_narrow.manifest（32 行で §118 完了）
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
echo "chain start $(date +%H:%M)"
MANIFEST=output/pass_micro.manifest ARMS='base=MPPI_WEDGE_CLASSIFY=1|gate_only=MPPI_PASS_GATE=1.6 MPPI_PASS_CLEAR=1.5' \
  S_LIST='92 180 300' V_RIVAL=2.5 GAP=8 TRIALS=2 aichallenge/utils/pass_micro.sh
echo "micro done $(date +%H:%M)"; sleep 10
python3 aichallenge/utils/pass_micro_report.py output/pass_micro.manifest > output/pass_micro_report.txt 2>&1
MANIFEST=output/duel4_narrow.manifest ROUNDS=8 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|gate_only=MPPI_WEDGE_CLASSIFY=1 MPPI_PASS_GATE=1.6 MPPI_PASS_CLEAR=1.5|crawl=MPPI_WEDGE_CLASSIFY=1 MPPI_V_MAX=2.5' \
  aichallenge/utils/duel4.sh
echo "CHAIN_DONE $(date +%H:%M)"
