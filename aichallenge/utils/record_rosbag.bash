#!/bin/bash

set -euo pipefail

PID=""

cleanup_rosbag() {
    if [ -z "${PID}" ]; then
        return 0
    fi
    if kill -0 "${PID}" 2>/dev/null; then
        echo "Rosbag recording cleanup... (PID/PGID=${PID})"
        kill -INT -- "-${PID}" 2>/dev/null || kill -INT "${PID}" 2>/dev/null || true
        wait "${PID}" 2>/dev/null || true
    fi
}

trap cleanup_rosbag EXIT SIGINT SIGTERM

# shellcheck disable=SC1091
source "/aichallenge/workspace/install/setup.bash"

# Topics with data (excluding 0-message topics from original bag)
# ⚠️⚠️ **このスクリプトはレース実行時には使われていない。**
#   実際に記録を起動するのは autostart_orchestrator_node.py:562 で、トピック一覧は
#   aichallenge_system/autostart_orchestrator_py/config/autostart_orchestrator.param.yaml
#   の `rosbag_topics`。**そちらを編集すること。**
#   2026-08-11 にここへ gear_cmd を足したが実行経路ではなかったため5日間記録されず、
#   脱出の診断で「後退指令が0%」という誤った所見を出しかけた（2026-08-16 に発見）。
TOPICS=(
    "/control/command/control_cmd"
    # 【2026-08-11 追加】脱出の前進相で車が後退したままだったのを race88 で見つけたが、
    # ギアが原因かどうかを mcap から確認できなかった（このリストに無かった）。
    # 向きはギアが決める（AWSIM は REVERSE + 正の speed で後退する）ので、
    # 指令速度だけ見ても前進/後退の区別がつかない。
    "/control/command/gear_cmd"
    "/clock"
    "/localization/acceleration"
    "/localization/kinematic_state"
)

# Run under its own process group so we can stop reliably without killing other recorders.
if command -v setsid >/dev/null 2>&1; then
    setsid ros2 bag record "${TOPICS[@]}" -o rosbag2_autoware -s mcap --compression-format zstd --compression-mode file &
else
    ros2 bag record "${TOPICS[@]}" -o rosbag2_autoware -s mcap --compression-format zstd --compression-mode file &
fi
PID=$!
wait "${PID}" || true
