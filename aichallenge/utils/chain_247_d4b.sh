#!/bin/bash
# 24/7 連結 §129-4（優先度↑・9/14 18:00 の F1 に間に合わせる）:
#   bw48 の後 → ① D4b 案D 荒らし 4 台 32（機構線＋害）→ ② F1 構成＋D4b 対 F1 構成 綺麗な 4 台 48（F1 の回帰）→ ③ fl48（後回し）
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
until [ "$(wc -l < output/duel4_bw96.manifest 2>/dev/null || echo 0)" -ge 48 ] && ! pgrep -f "^/bin/bash aichallenge/utils/duel4.sh$" >/dev/null; do sleep 60; done
echo "bw48 done, starting d4b crawl $(date +%H:%M)"; sleep 30
D4B='MPPI_ARC_STEP=0.12 MPPI_ARC_V_FLOOR=0.24 MPPI_ARC_DT_MAX=0.50'
MANIFEST=output/duel4_d4b_crawl.manifest ROUNDS=8 \
  ARMS="base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|d4b=MPPI_WEDGE_CLASSIFY=1 $D4B|crawl=MPPI_WEDGE_CLASSIFY=1 MPPI_V_MAX=2.5" \
  aichallenge/utils/duel4.sh
echo "D4B_CRAWL_DONE $(date +%H:%M)"; sleep 30
F1='ESCAPE_REAR_GUARD=4.0 MPPI_WALL_CUT_PUSH=1.0 MPPI_WEDGE_CLASSIFY=1'
echo "starting d4b clean (F1 構成) $(date +%H:%M)"
MANIFEST=output/duel4_d4b_clean.manifest ROUNDS=12 \
  ARMS="f1=$F1|f1r=$F1|f1d4b=$F1 $D4B|f1d4br=$F1 $D4B" \
  aichallenge/utils/duel4.sh
echo "D4B_CLEAN_DONE $(date +%H:%M)"; sleep 30
echo "starting fl A/B $(date +%H:%M)"
MANIFEST=output/duel4_fl48.manifest ROUNDS=12 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|fl=MPPI_WEDGE_CLASSIFY=1 BOOST_FRONT_LAT=1.5|flr=MPPI_WEDGE_CLASSIFY=1 BOOST_FRONT_LAT=1.5' \
  aichallenge/utils/duel4.sh
echo "FL48_DONE $(date +%H:%M)"
