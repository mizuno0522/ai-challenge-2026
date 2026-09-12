#!/bin/bash
# 24/7 連結 §129.3: bw48（duel4_bw96.manifest 48 行）が終わってから、BOOST_FRONT_LAT=1.5 の A/B を 48 レース。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
until [ "$(wc -l < output/duel4_bw96.manifest 2>/dev/null || echo 0)" -ge 48 ] && ! pgrep -f "^/bin/bash aichallenge/utils/duel4.sh$" >/dev/null; do sleep 60; done
echo "bw48 done, starting fl A/B $(date +%H:%M)"; sleep 30
MANIFEST=output/duel4_fl48.manifest ROUNDS=12 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|fl=MPPI_WEDGE_CLASSIFY=1 BOOST_FRONT_LAT=1.5|flr=MPPI_WEDGE_CLASSIFY=1 BOOST_FRONT_LAT=1.5' \
  aichallenge/utils/duel4.sh
echo "FL48_DONE $(date +%H:%M)"
