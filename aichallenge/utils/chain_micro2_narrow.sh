#!/bin/bash
# 09-11 深夜の連結 v2: ②'（狭い帯に入る配置・相手 2.5/3.5・base|gate_only|slow_gate）→ §118 荒らし 4 台 32 レース。
# 進捗: output/pass_micro2_v2.5.manifest / _v3.5（各 18 行で②'完了）→ output/duel4_narrow.manifest（32 行で §118 完了）
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
echo "chain2 start $(date +%H:%M)"
for VR in 2.5 3.5; do
  MANIFEST=output/pass_micro2_v${VR}.manifest \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|gate_only=MPPI_PASS_GATE=1.6 MPPI_PASS_CLEAR=1.5|slow_gate=MPPI_SLOW_GATE_RIVAL=2.8 MPPI_SLOW_PASS_GATE=1.6 MPPI_SLOW_PASS_CLEAR=1.5' \
  S_LIST='40 130 246' V_RIVAL=$VR GAP=8 TRIALS=1 aichallenge/utils/pass_micro.sh
done
echo "micro2 done $(date +%H:%M)"; sleep 10
for VR in 2.5 3.5; do echo "=== 相手 $VR m/s"; python3 aichallenge/utils/pass_micro_report.py output/pass_micro2_v${VR}.manifest; done > output/pass_micro2_report.txt 2>&1
MANIFEST=output/duel4_narrow.manifest ROUNDS=8 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|gate_only=MPPI_WEDGE_CLASSIFY=1 MPPI_PASS_GATE=1.6 MPPI_PASS_CLEAR=1.5|crawl=MPPI_WEDGE_CLASSIFY=1 MPPI_V_MAX=2.5' \
  aichallenge/utils/duel4.sh
echo "CHAIN2_DONE $(date +%H:%M)"
