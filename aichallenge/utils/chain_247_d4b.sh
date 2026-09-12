#!/bin/bash
# 24/7 連結 §129-4: fl48（duel4_fl48.manifest 48 行）が終わってから、D4b 案D を荒らし 4 台 32 レース。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
until [ "$(wc -l < output/duel4_fl48.manifest 2>/dev/null || echo 0)" -ge 48 ] && ! pgrep -f "^/bin/bash aichallenge/utils/duel4.sh$" >/dev/null; do sleep 60; done
echo "fl48 done, starting d4b crawl $(date +%H:%M)"; sleep 30
MANIFEST=output/duel4_d4b_crawl.manifest ROUNDS=8 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|d4b=MPPI_WEDGE_CLASSIFY=1 MPPI_ARC_STEP=0.12 MPPI_ARC_V_FLOOR=0.24 MPPI_ARC_DT_MAX=0.50|crawl=MPPI_WEDGE_CLASSIFY=1 MPPI_V_MAX=2.5' \
  aichallenge/utils/duel4.sh
echo "D4B_CRAWL_DONE $(date +%H:%M)"
