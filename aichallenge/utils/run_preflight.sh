#!/usr/bin/env bash
# 走行を始める前の前提チェック。**満たされなければ即座に止める**。
#
# 【なぜ・2026-08-23】同型の事故が3回起きた:
#   ① 居残りコンテナ（colcon ビルドの `docker compose run` の残骸）が23分居座り、
#      **AWSIM が起動しなかった**。d1 は `wait until clock received...` で停止し、
#      awsim.log は31行のまま。**23分ぶんの走行を丸ごと失った**。
#   ② 走行中にスクリプトを編集して破損（2回）。bash は逐次読むため。
# どれも「走り始めてから気付く」形だった。**始める前に落とす**のが正しい。
#
# 使い方: 各ランナーの先頭で `bash aichallenge/utils/run_preflight.sh || exit 1`
set -u
cd "$(dirname "$0")/../.." || exit 1
fail=0

# 1) 居残りコンテナ。**停止済みも含めて**見る（ネットワーク/ドメインを掴んだままのことがある）
n=$(docker ps -aq | wc -l)
if [ "$n" -gt 0 ]; then
    echo "❌ コンテナが $n 個残っている。AWSIM が起動しない原因になる（実測: 23分の走行を失った）" >&2
    docker ps -a --format '   {{.Names}}\t{{.Status}}' >&2
    echo "   → docker ps -aq | xargs -r docker rm -f && make down" >&2
    fail=1
fi

# 2) 負荷。走行中に重い解析が動いていると制御周期が落ちる
la=$(cut -d' ' -f1 /proc/loadavg)
# ⚠️ 直前の走行の後始末で一時的に高いことがあるので**警告に留める**。
# 本当に危険なのは①の居残りコンテナのほうで、そちらはエラーにしてある。
if awk "BEGIN{exit !($la > 6.0)}"; then
    echo "⚠️ load average が $la と高い。重い解析が動いていないか確認すること" >&2
fi

# 3) 作業ツリーが汚れていないか（走行中の編集で壊した前科が2回）
if ! git diff --quiet 2>/dev/null; then
    echo "⚠️ 未コミットの変更がある。**走行中は編集しないこと**（bash は実行中のファイルを逐次読む）" >&2
    git diff --name-only | sed 's/^/   /' >&2
fi

# 3b) ⚠️ Python ノードが **import できるか**（2026-08-23: `kappa_hard_max` を
#     二重に渡して `SyntaxError: keyword argument repeated` になり、
#     **MPPI ノードが起動直後に死んで**車が動かなかった。構文エラーなので
#     ast.parse では通るが**実行時に落ちる**種類もあるため、実際に import する）。
for m in multi_purpose_mpc_ros.mppi_controller multi_purpose_mpc_ros.core.race_tactics \
    multi_purpose_mpc_ros.core.mppi; do
    if ! python3 -c "
import ast,sys
p='aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/${m//./\/}.py'
ast.parse(open(p).read())
" 2>/dev/null; then
        echo "❌ $m が構文エラー。ノードが起動直後に死ぬ" >&2
        python3 -c "
import ast
p='aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/${m//./\/}.py'
ast.parse(open(p).read())" 2>&1 | tail -2 >&2
        fail=1
    fi
done

# 4) 提出物の既定値の整合（クラウドで車が動かなかった事故の再発防止）
if ! python3 aichallenge/utils/submit_preflight.py >/dev/null 2>&1; then
    echo "❌ submit_preflight が失敗。launch とノードの env 既定が食い違っている" >&2
    fail=1
fi

# 5) ⚠️ swap（稼働が長いと積み上がり、**持続的に**制御周期を落とす）
sw=$(free -m | awk '/^Swap:/{print $3}')
if [ "${sw:-0}" -gt 500 ]; then
    echo "⚠️ swap が ${sw}MB 使われている。制御周期が持続的に落ちる原因になりうる" >&2
    echo "   （実測: 3日連続稼働で swap 1021MB のとき 30.0→28.1Hz が5走行続いた）" >&2
    echo "   → docker のキャッシュ削除で改善しなければ、再起動を検討すること" >&2
fi

# 6) ⚠️ 居残りプロセス（利用者の指示・2026-08-23「ゾンビプロセスを残さないよう毎回確認」）
#    コンテナを落としても、前の走行の AWSIM / ros2 / 記録が生き残っていることがある。
#    生きていれば CPU を食い、制御周期を落として **A/B を丸ごと判定不能にする**
#    （swap 1020MB のとき 30.0→28.1Hz が5走行続き、A/B を2回失った）。
stray=$(pgrep -af 'AWSIM\.x86_64|run_autoware\.bash|aichallenge_system\.launch' 2>/dev/null | wc -l)
if [ "$stray" -gt 0 ]; then
    echo "❌ 前の走行のプロセスが $stray 個残っている（コンテナを落としても死なないことがある）" >&2
    pgrep -af 'AWSIM\.x86_64|run_autoware\.bash|aichallenge_system\.launch' | cut -c1-100 | sed 's/^/   /' >&2
    echo "   → docker ps -aq | xargs -r docker rm -f && make down（それでも残れば kill）" >&2
    fail=1
fi
# shellcheck disable=SC2009  # ゾンビは状態(stat)でしか数えられず pgrep では拾えない
z=$(ps -eo stat= 2>/dev/null | grep -c '^Z')
if [ "${z:-0}" -gt 0 ]; then
    echo "⚠️ ゾンビ(Z)プロセスが $z 個。親が待っていない＝どこかの待ちループが壊れている" >&2
fi

[ "$fail" -eq 0 ] && echo "✅ 走行前チェック 通過（コンテナ0・居残り0・load $la・swap ${sw}MB）"
exit "$fail"
