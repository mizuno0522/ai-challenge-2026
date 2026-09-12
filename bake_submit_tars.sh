#!/bin/bash
# 09-13 提出用の tar を 2 本焼く（§123）。F2 = main の SIM 既定／F1 = launch 2 行を実機値に。
# 前提: 走行が止まっている（docker ps 空・load<1.5）・git clean。実行後に F1 の launch 変更は元へ戻す（ブランチ+tag に残す）。
set -eu
cd /home/mizuno/aichallenge-racingkart
[ -z "$(docker ps -q)" ] || { echo "コンテナが動いている"; exit 1; }
[ -z "$(git status --porcelain -uno)" ] || { echo "git が clean でない"; exit 1; }
L=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml
D=$(date +%m%d); BASE=$(git rev-parse --short HEAD)
echo "== F2 (SIM 既定) from $BASE"
./make_submit_tar.sh submit/F2_sim_${D}.tar.gz
git tag -f F2_sim_${D} >/dev/null
echo "== F1 (実機: rear_guard 4.0 / wall_cut_push 1.0)"
git checkout -q -B release/F1_real_${D}
sed -i 's/name="escape_rear_guard_m" value="$(env ESCAPE_REAR_GUARD 0.0)"/name="escape_rear_guard_m" value="$(env ESCAPE_REAR_GUARD 4.0)"/; s/name="wall_cut_push_sec" value="$(env MPPI_WALL_CUT_PUSH 0.0)"/name="wall_cut_push_sec" value="$(env MPPI_WALL_CUT_PUSH 1.0)"/' "$L"
grep -q 'ESCAPE_REAR_GUARD 4.0' "$L" && grep -q 'MPPI_WALL_CUT_PUSH 1.0' "$L" || { echo "launch の書き換えに失敗"; git checkout -q -- "$L"; git checkout -q main; exit 1; }
git commit -qam "release(F1_real_${D}): 実機用 — escape_rear_guard_m 4.0 / wall_cut_push_sec 1.0（runbook §6）

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01CuoZNVgMUcDbhoxV44hkab"
./make_submit_tar.sh submit/F1_real_${D}.tar.gz
git tag -f F1_real_${D} >/dev/null
git checkout -q main
echo "== 展開確認"
for t in F2_sim F1_real; do
  T=$(mktemp -d); tar -xzf submit/${t}_${D}.tar.gz -C "$T"
  echo "$t: $(grep -ho 'ESCAPE_REAR_GUARD [0-9.]*\|MPPI_WALL_CUT_PUSH [0-9.]*\|MPPI_SLOW_GATE_RIVAL [0-9.]*\|ESCAPE_STALL_CUT [0-9.]*' $(find "$T" -name mpc.launch.xml) | tr '\n' ' ')  entries=$(tar -tzf submit/${t}_${D}.tar.gz | wc -l)  pycache=$(tar -tzf submit/${t}_${D}.tar.gz | grep -c __pycache__ || true)"
  rm -rf "$T"
done
md5sum submit/F2_sim_${D}.tar.gz submit/F1_real_${D}.tar.gz | tee submit/md5_${D}.txt
echo "BAKE_DONE $(date +%H:%M)  — 次: 各 tar で ./docker_build.sh eval --submit <tar> → make eval（env なし）→ 6 周・罰 0 を確認"
