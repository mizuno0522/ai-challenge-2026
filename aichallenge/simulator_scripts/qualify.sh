#!/bin/bash
#
# クラウド予選環境の再現。
#
# 【なぜ必要か・2026-07-30】eval.sh / dev.sh / parallel.sh はいずれもクラウド予選と
# 条件が違い、レース結果を予測できない。クラウド予選のログ(run 20260729-221950 /
# 20260730-135851)と手元の eval を突き合わせて分かった差は3つ:
#
#   1. 台数        eval.sh は1台。クラウドは3台(d1=自車, d2/d3 がライバル)。
#                  1台走行では接触も追い越しも一度も起きない。
#   2. --collisions parallel.sh は off。クラウドは既定の on。
#                  車車間の当たり判定そのものが無効になっていた。
#   3. --handicap / --wall-recovery
#                  ローカルは全スクリプトが off（parallel.sh の handicap だけ on）。
#                  クラウドはどちらも既定の on。
#                  handicap は「先頭車の加速度を落とす」もので、同一走行の実測で
#                  先頭時 p95 加速度 0.30-0.51 m/s^2 に対し非先頭時 0.55-0.81 m/s^2。
#                  wall-recovery on だと壁/車に接触したとき、速度が
#                  +1.39m/s(=5km/h) に約10秒固定されてから解放される（1回あたり
#                  再加速込みで実測18-40秒の損失）。
#
# この差のせいで、手元では 40-41s/lap・ペナルティ0 の同じコードがクラウドでは
# 接触4-8回・2位で負けていた。レース挙動（追い越し・接触・ハンディキャップ）を
# 見るときは必ずこのスクリプトを使うこと。単独ラップタイムの A/B だけが eval.sh の
# 役目で、順位の予測には使えない。
#
# 使い方:
#   make simulator-qualify                     # AWSIM のみ
#   for p in 1 2 3; do ROS_DOMAIN_ID=$p docker compose -p $p up -d autoware; done
# もしくは:
#   make qualify                               # AWSIM + Autoware 3台をまとめて起動

AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

# 車両数: 第1引数（既定 3 = クラウド予選と同じ）
vehicles="${1:-3}"

# 【結果 json の置き場・2026-07-31】AWSIM の JudgeSystem は d<N>-result-details.json と
# result-summary.json を **カレントディレクトリ** に書く。run_simulator.bash は cwd を
# /aichallenge のままにするので、放っておくと走行のたびに /aichallenge 直下の同じ
# ファイルが上書きされ、走行とペナルティの対応が取れなくなる（実際 run 20260731-000030 の
# 結果を探すのに手間取った）。ログディレクトリへ移動してから起動し、走行ごとに
# 独立した結果が残るようにする。ペナルティ内訳(crash/wall/over)はここにしか出ない。
cd "${LOG_DIR:-/output}" || exit 1

exec "$AWSIM_DIRECTORY/AWSIM.x86_64" \
    --venue citycircuit \
    --start-mode sync \
    --start-count-seconds 5 \
    --vehicles "${vehicles}" \
    --npcs 0 \
    --boosts 2 \
    --laps "${LAPS:-6}" \
    --timeout "${RACE_TIMEOUT:-600}" \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap on \
    --wall-recovery on \
    --ranking on \
    --camera off \
    --lidar off \
    --target-fps 30
# 【描画を削る・2026-07-31】Autoware N台ぶんと AWSIM が1台のPCを取り合うため、
# 描画に回す CPU を削って制御ループへ渡す。mpc_controller の制御周期の実測
# (Ryzen 5 4600H / 12スレッド、参考: クラウドは1台1マシンで 39.7Hz):
#   3台・rviz有り・60fps   13.6 Hz  → 壁ペナルティ 49件 / 3台合計 1268s
#   3台・rviz無し・30fps   26.9 Hz  → 壁ペナルティ  7件 / 3台合計  883s
#   3台・rviz無し・20fps   26.1 Hz  → 壁ペナルティ 43件 / 3台合計 1276s
# 【重要】26Hz 付近では同一コードでもペナルティが 7件と43件に振れる。制御周期が
# 足りない領域では走行間のばらつきがパラメータの効果を完全に埋める。この帯域で
# A/B をしてはいけない。台数を減らして 30Hz 以上を確保すること（第1引数）。
# 制御周期が落ちても操舵指令の中身は正常に見えるので、ログだけでは気づけない。
# 走行後は必ず utils/race_report.py で確認すること。

# 【❌ -headless は撤回・2026-08-15 06:40】**AWSIM が SIGSEGV で落ちる。**
#   output/ の awsim.log 705本を全数走査した結果:
#       headless    **5 / 7 本**でクラッシュ（mono_thread_is_foreign → mono_thread_set_name）
#       非headless  **0 / 698 本**
#       Fisher 両側 **p = 1.5e-11**
#   1本は 11分走ってから exit 139 で死に、A/B の走行が1本無効になった。
#   得られるはずだった利得（周期 36.6→38.9/35.3Hz、30Hz未満の窓 4→0/1件）は n=2 で、
#   **標本が壊れる危険と釣り合わない**。制御周期の問題は別の手段で解く。
#   ⚠️ 一度「-headless 無しでも出た」という情報を根拠に続行を判断しかけたが、
#      自分で全数走査したら**逆だった**。他人の測定値は出所を確かめてから使うこと。
#
# 【描画を切る・2026-08-15】このPCは AMD Radeon で NVIDIA/CUDA が無い。
# --camera/--lidar off・30fps でも AWSIM 単独で **CPU 93.8%** を使っており、
# 2台構成の制御周期が 30.5-38.9Hz（公称40Hz）まで落ちて、22走行中3本が無効になった。
# 上の実測表のとおり 26Hz 付近では同一コードでも壁ペナルティが 7件と43件に振れるため、
# その帯域に近づくこと自体が測定を壊す。描画は測定に使っていないので落とす。
# ⚠️ 画面監視を失う代償がある。2026-08-14 に利用者が画面で
#   「P2が壁に乗り上げた」「シミュレータが起動していない」の2件を捕まえている。
#   後者は night_ab.sh に検出を実装済み。前者に相当する自動検出も入れること。
# ⚠️ 走行結果（周回・ラップタイム・罰）が変わらないことを確認してから本採用する。

# Cameraを使う場合 : --camera cpu or gpu
# LiDARを使う場合 : --lidar cpu or gpu
# GPUがない場合 -headlessを末尾に追加
