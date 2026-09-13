#!/bin/bash
# 9/14 用（§129.3-判定）: F2（SIM 決勝）＋発進ブーストの横フィルタ `boost_front_lat_m` 1.5 の tar を焼く。
# 機構は bt_navigator（C++）。変更は reference.launch.xml の既定 1 行だけ（0.0 → 1.5）。
# ⚠️ 独立再現 32（duel4_fl32b）が合格してから実行すること。
# 前提: 走行が止まっている（docker ps 空）・git clean（追跡外は無視）。実行後は main へ戻す。
set -eu
cd /home/mizuno/aichallenge-racingkart
[ -z "$(docker ps -q)" ] || { echo "コンテナが動いている"; exit 1; }
[ -z "$(git status --porcelain -uno)" ] || { echo "git が clean でない"; exit 1; }
L=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/reference.launch.xml
D=$(date +%m%d)
git checkout -q -B release/F2_sim_fl_${D}
sed -i 's|name="boost_front_lat_m" value="$(env BOOST_FRONT_LAT 0.0)"|name="boost_front_lat_m" value="$(env BOOST_FRONT_LAT 1.5)"|' "$L"
grep -q 'BOOST_FRONT_LAT 1.5' "$L" || { echo "書き換え失敗"; git checkout -q -- "$L"; git checkout -q main; exit 1; }
# 陰性対照: 他の既定が動いていないこと（F2 は既定のまま＝実機用の 2 行は 0.0 のはず）
M=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml
grep -q 'ESCAPE_REAR_GUARD 0.0' "$M" && grep -q 'MPPI_WALL_CUT_PUSH 0.0' "$M" && grep -q 'MPPI_ARC_STEP 0.0' "$M" || { echo "F2 の既定が汚れている"; git checkout -q -- "$L"; git checkout -q main; exit 1; }
git commit -qam "release(F2_sim_fl_${D}): SIM 決勝用 — 発進ブーストの横フィルタ boost_front_lat_m 1.5（幻の前方車でポール以外が撃てない件・§129.3）

Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01CuoZNVgMUcDbhoxV44hkab"
./make_submit_tar.sh submit/F2_sim_fl_${D}.tar.gz
git tag -f F2_sim_fl_${D} >/dev/null; git checkout -q main
T=$(mktemp -d); tar -xzf submit/F2_sim_fl_${D}.tar.gz -C "$T"
echo "展開確認: $(grep -ho 'BOOST_FRONT_LAT [0-9.]*' $(find "$T" -name reference.launch.xml) | tr '\n' ' ') / $(grep -ho 'ESCAPE_REAR_GUARD [0-9.]*\|MPPI_ARC_STEP [0-9.]*' $(find "$T" -name mpc.launch.xml) | tr '\n' ' ')  entries=$(tar -tzf submit/F2_sim_fl_${D}.tar.gz | wc -l)"; rm -rf "$T"
md5sum submit/F2_sim_fl_${D}.tar.gz | tee -a submit/md5_${D}.txt
echo "BAKE_DONE $(date +%H:%M) — 次: ./docker_build.sh eval --submit submit/F2_sim_fl_${D}.tar.gz → make eval（env なし）→ 6 周・罰 0・清走 240 秒台"
