#!/bin/bash
# 24/7 連結 §129-1: 帰無 4 つ組 2 本目（duel4_null0912b）が 32 行になるのを待ってから、ブースト区間解除の A/B を 48 レース（09-09 の 45 レースと合算して判定）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
until [ "$(wc -l < output/duel4_null0912b.manifest)" -ge 32 ] && ! pgrep -f "^/bin/bash aichallenge/utils/duel4.sh$" >/dev/null; do sleep 60; done
echo "null-b done, starting bw A/B $(date +%H:%M)"; sleep 30
MANIFEST=output/duel4_bw96.manifest ROUNDS=12 \
  ARMS='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|bw=MPPI_WEDGE_CLASSIFY=1 BOOST_WINDOWS_OFF=1|bwr=MPPI_WEDGE_CLASSIFY=1 BOOST_WINDOWS_OFF=1' \
  aichallenge/utils/duel4.sh
echo "BW48_DONE $(date +%H:%M)"
