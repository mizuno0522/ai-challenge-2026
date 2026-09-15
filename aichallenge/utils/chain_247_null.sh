#!/bin/bash
# 09-15 夜: 帰無 4 つ組を 2 本連結（通知待ちで GPU を空けないため・§129.8）。
# ①提出コードの基線を積む ②main の新規コード（案 R・BOOST_START_REQUIRE_GRID 既定 0.0）が
# **既定で無風**であることを 128 台 ×2 で確認する（合格線 8）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
A='base=MPPI_WEDGE_CLASSIFY=1|baser=MPPI_WEDGE_CLASSIFY=1|basec=MPPI_WEDGE_CLASSIFY=1|based=MPPI_WEDGE_CLASSIFY=1'
for n in 1 2; do
  echo "null32 #$n start $(date +%H:%M)"
  MANIFEST=output/duel4_null32c.manifest ROUNDS=8 ARMS="$A" aichallenge/utils/duel4.sh
  echo "null32 #$n done $(date +%H:%M)"
done
echo "CHAIN_NULL_DONE $(date +%H:%M)"
