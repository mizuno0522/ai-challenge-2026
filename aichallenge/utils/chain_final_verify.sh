#!/bin/bash
# §130.4 最終検証: 提出 tar そのものから焼いて env なし eval を通す（09-16・走行が空いてから）。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
echo "=== pytest $(date +%H:%M) ==="
(cd aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros && timeout 900 python3 -m pytest test/ -q 2>&1 | tail -5)
echo "=== まっさら build（提出 tar から） $(date +%H:%M) ==="
timeout 3600 ./docker_build.sh eval --submit submit/F2_sim_0912.tar.gz 2>&1 | tail -8
echo "=== env なし eval $(date +%H:%M) ==="
timeout 2400 make eval 2>&1 | tail -6
echo "FINAL_VERIFY_DONE $(date +%H:%M)"
