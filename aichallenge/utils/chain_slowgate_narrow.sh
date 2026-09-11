#!/bin/bash
# 09-12 朝の連結（§120 段 3）: 荒らし 4 台 32 レース・slow_gate（閾 2.8・1.6/1.5）対 base・帰無ペア付き。
# 進捗: output/duel4_slowgate.manifest（32 行で完了）。判定: strict_report.py <manifest> slow_gate ＋ crash_by_lead_speed.py
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
echo "chain_slowgate start $(date +%H:%M)"
MANIFEST=output/duel4_slowgate.manifest ROUNDS=8 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|slow_gate=MPPI_WEDGE_CLASSIFY=1 MPPI_SLOW_GATE_RIVAL=2.8 MPPI_SLOW_PASS_GATE=1.6 MPPI_SLOW_PASS_CLEAR=1.5|crawl=MPPI_WEDGE_CLASSIFY=1 MPPI_V_MAX=2.5' \
  aichallenge/utils/duel4.sh
echo "CHAIN_SLOWGATE_DONE $(date +%H:%M)"
