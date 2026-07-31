#!/bin/bash

SCRIPT_DIR="$(dirname "$0")/simulator_scripts"
# SIM_MODE は "qualify 2" のようにモード名と引数を含められる（docker compose は
# コマンドラインではなく環境変数でしか渡せないため）。argv が空のときだけ語分割する。
if [ $# -eq 0 ]; then
    # shellcheck disable=SC2086  # 語分割は意図的
    set -- ${SIM_MODE:-simulator}
fi
mode="${1}"
shift

# dev2 / gate2 等は dev.sh / gate.sh に番号を渡すエイリアス
[[ ${mode} =~ ^(dev|gate)([0-9]+)$ ]] && set -- "${BASH_REMATCH[2]}" "$@" && mode="${BASH_REMATCH[1]}"

# simulator_scripts 内のスクリプトを呼び出す
script="${SCRIPT_DIR}/${mode}.sh"
if [[ ! -f ${script} ]]; then
    echo "[ERROR] unknown mode '${mode}' (supported: $(basename -s .sh "${SCRIPT_DIR}"/*.sh | xargs) dev<N> gate<N>)" >&2
    exit 1
fi

log_dir="${LOG_DIR:-/output}"
mkdir -p "${log_dir}"
exec >"${log_dir}/awsim.log" 2>&1

echo "[INFO] Starting AWSIM: ${mode}.sh $*"
exec bash "${script}" "$@"
