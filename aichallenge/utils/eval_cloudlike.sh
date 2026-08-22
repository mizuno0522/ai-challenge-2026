#!/usr/bin/env bash
# **クラウドと同じ条件**で eval を回す。compose を経由せず `docker run` で直接起動し、
# **環境変数を一切注入しない**。
#
# なぜ要るか（2026-08-22・実害あり）
# ---------------------------------
# MPPI をリリースしたがクラウドで車が1mmも動かず敗退した。原因は
#     launch `$(env CONTROL_STACK mppi)` 既定 mppi / ノード `environ.get(...,"mpc")` 既定 mpc
# の不一致で、env の無い環境ではノード側が効き、指令が誰も購読しないトピックへ出ていた。
#
# ⚠️ **ローカルの `make eval` では絶対に再現しない。** compose の `autoware-base` が
# `CONTROL_STACK=${CONTROL_STACK:-mppi}` を注入するので、eval は常に env 付きで走る。
# 一方クラウドは compose を使わない。＝ **検証環境が本番環境と違っていた。**
#
# このスクリプトは compose を使わず、`--env` を1つも渡さずに eval イメージを起動する。
# **提出前に必ずこれを通すこと。** `make eval` が通っても、これが落ちれば本番で動かない。
set -u
cd "$(dirname "$0")/../.." || exit 1

IMAGE=${IMAGE:-aichallenge-2025-eval}
OUT=${OUT:-$PWD/output}
echo "=== クラウド相当 eval（env 注入なし・compose 非経由） ==="
echo "  image: $IMAGE"
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "❌ イメージが無い。先に ./docker_build.sh eval を実行すること" >&2
    exit 1
fi
mkdir -p "$OUT"
# ⚠️ --env を1つも渡さない。ここが肝。compose の environment 相当は**与えない**。
# ⚠️ **グラフィック関連は compose の eval サービスと同じものを渡すこと。**
# これを省くと AWSIM が起動できず awsim_state_manager / autostart_orchestrator が
# exit -6 で死ぬ（2026-08-22 実測）。それは**提出物の欠陥ではなくこのスクリプトの不備**で、
# 「動かない」の原因を取り違える。⚠️ ただし **--env は依然として1つも渡さない**
# （env 注入の有無がこのスクリプトの目的そのもの）。DISPLAY だけは描画に要るので渡す。
docker run --rm --privileged --network host \
    -u "$(id -u):$(id -g)" \
    -e DISPLAY="${DISPLAY:-:0}" \
    -v "$OUT":/output \
    -v "$PWD/vehicle/cyclonedds.xml":/opt/autoware/cyclonedds.xml \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v /dev/dri:/dev/dri \
    -v "${XAUTHORITY:-/dev/null}":"${XAUTHORITY:-/dev/null}":rw \
    -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
    "$IMAGE" bash -lc "exec /aichallenge/run_evaluation.bash"
