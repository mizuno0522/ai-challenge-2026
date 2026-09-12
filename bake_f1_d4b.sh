#!/bin/bash
# 9/13 用（§129-4.2）: F1（実機）＋D4b 案D の tar を焼く。launch の既定 5 行を書き換え → tar → 展開確認 → md5。ブランチ+tag に残す。
# 前提: 走行が止まっている（docker ps 空）・git clean（追跡外は無視）。実行後は main へ戻す。
set -eu
cd /home/mizuno/aichallenge-racingkart
[ -z "$(docker ps -q)" ] || { echo "コンテナが動いている"; exit 1; }
[ -z "$(git status --porcelain -uno)" ] || { echo "git が clean でない"; exit 1; }
L=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml
D=$(date +%m%d); BASE=$(git rev-parse --short HEAD)
git checkout -q -B release/F1_real_d4b_${D}
sed -i 's/name="escape_rear_guard_m" value="$(env ESCAPE_REAR_GUARD 0.0)"/name="escape_rear_guard_m" value="$(env ESCAPE_REAR_GUARD 4.0)"/; s/name="wall_cut_push_sec" value="$(env MPPI_WALL_CUT_PUSH 0.0)"/name="wall_cut_push_sec" value="$(env MPPI_WALL_CUT_PUSH 1.0)"/; s/name="arc_step_m" value="$(env MPPI_ARC_STEP 0.0)"/name="arc_step_m" value="$(env MPPI_ARC_STEP 0.12)"/; s/name="arc_v_floor" value="$(env MPPI_ARC_V_FLOOR 0.5)"/name="arc_v_floor" value="$(env MPPI_ARC_V_FLOOR 0.24)"/; s/name="arc_dt_max" value="$(env MPPI_ARC_DT_MAX 0.30)"/name="arc_dt_max" value="$(env MPPI_ARC_DT_MAX 0.50)"/' "$L"
for k in 'ESCAPE_REAR_GUARD 4.0' 'MPPI_WALL_CUT_PUSH 1.0' 'MPPI_ARC_STEP 0.12' 'MPPI_ARC_V_FLOOR 0.24' 'MPPI_ARC_DT_MAX 0.50'; do grep -q "$k" "$L" || { echo "書き換え失敗: $k"; git checkout -q -- "$L"; git checkout -q main; exit 1; }; done
git commit -qam "release(F1_real_d4b_${D}): 実機用 — rear_guard 4.0 / wall_cut_push 1.0 ＋ D4b 案D（arc 0.12 / floor 0.24 / dt_max 0.50）

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01CuoZNVgMUcDbhoxV44hkab"
./make_submit_tar.sh submit/F1_real_d4b_${D}.tar.gz
git tag -f F1_real_d4b_${D} >/dev/null; git checkout -q main
T=$(mktemp -d); tar -xzf submit/F1_real_d4b_${D}.tar.gz -C "$T"
echo "展開確認: $(grep -ho 'ESCAPE_REAR_GUARD [0-9.]*\|MPPI_WALL_CUT_PUSH [0-9.]*\|MPPI_ARC_STEP [0-9.]*\|MPPI_ARC_V_FLOOR [0-9.]*\|MPPI_ARC_DT_MAX [0-9.]*' $(find "$T" -name mpc.launch.xml) | tr '\n' ' ')  entries=$(tar -tzf submit/F1_real_d4b_${D}.tar.gz | wc -l)"; rm -rf "$T"
md5sum submit/F1_real_d4b_${D}.tar.gz | tee -a submit/md5_${D}.txt
echo "BAKE_DONE $(date +%H:%M) — 次: ./docker_build.sh eval --submit submit/F1_real_d4b_${D}.tar.gz → make eval（env なし）→ 6 周・罰 0"
