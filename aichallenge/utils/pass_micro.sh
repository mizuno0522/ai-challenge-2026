#!/bin/bash
# 追い越しマイクロ土俵のランナー（09-11）。自車を s_ego に置き、その GAP m 前を V_RIVAL で走る合成ゴーストを流す。
# 使い方: ARMS='base=|narrow=MPPI_PASS_GATE=1.6 MPPI_PASS_CLEAR=1.5 MPPI_R_SAFE_LAT=1.5' \
#         S_LIST='92 180 300' V_RIVAL=2.5 GAP=8 TRIALS=3 aichallenge/utils/pass_micro.sh
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
IFS='|' read -ra _p <<<"${ARMS:?}"; NAMES=(); ENVS=()
for kv in "${_p[@]}"; do NAMES+=("${kv%%=*}"); ENVS+=("${kv#*=}"); done
S_LIST=${S_LIST:-92 180 300}; V_RIVAL=${V_RIVAL:-2.5}; GAP=${GAP:-8}; TRIALS=${TRIALS:-3}
MANIFEST=${MANIFEST:-output/pass_micro.manifest}; DEADLINE=${DEADLINE:-75}
[ -f "$MANIFEST" ] || : >"$MANIFEST"
run_one() { # arm env s
    local arm=$1 envs=$2 s=$3 RUN LD start
    make down >/dev/null 2>&1; docker compose -p 1 down --remove-orphans >/dev/null 2>&1
    docker rm -f $(docker ps -aq --filter name=autoware-command-run) >/dev/null 2>&1; sleep 4
    RUN=$(date +%Y%m%d-%H%M%S); LD="/output/${RUN}"; mkdir -p "output/${RUN}"
    python3 aichallenge/utils/pass_micro_scenario.py --s "$s" ${PM_EXTRA:-} > aichallenge/stuck_scen/pm.yaml
    python3 aichallenge/utils/ghost_synth.py --s0 "$(python3 -c "print($s+$GAP)")" --v "$V_RIVAL" --dur 90 --out aichallenge/utils/ghost_tracks/pm.npz >/dev/null
    LOG_DIR=$LD SIM_MODE="pass-micro pm" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1; sleep 5
    # shellcheck disable=SC2086
    (env $envs MPPI_WEDGE_CLASSIFY=1 LOG_DIR="$LD" ROS_DOMAIN_ID=1 RUN_MODE=awsim-no-viz docker compose -p 1 up -d autoware) >/dev/null 2>&1; sleep 18
    (CMD="source /opt/ros/humble/setup.bash; source /aichallenge/workspace/install/setup.bash; python3 /aichallenge/utils/v2x_ghost.py --track /aichallenge/utils/ghost_tracks/pm.npz" ROS_DOMAIN_ID=1 docker compose -p 1 run -d --rm --no-deps autoware-command) >/dev/null 2>&1
    start=$(date +%s)
    while true; do [ -f "output/${RUN}/result-summary.json" ] && break; [ $(($(date +%s)-start)) -gt "$DEADLINE" ] && break; sleep 3; done
    sleep 2; make down >/dev/null 2>&1
    printf '%s\t%s\t%s\t%s\n' "$arm" "$RUN" "$s" "$V_RIVAL" >>"$MANIFEST"; echo "  -> $arm s=$s $RUN"
}
for _ in $(seq 1 "$TRIALS"); do for s in $S_LIST; do
    for i in "${!NAMES[@]}"; do run_one "${NAMES[$i]}" "${ENVS[$i]}" "$s"; done
    for ((i=${#NAMES[@]}-1; i>=0; i--)); do run_one "${NAMES[$i]}" "${ENVS[$i]}" "$s"; done   # ABBA
done; done
docker rm -f $(docker ps -aq --filter name=autoware-command-run) >/dev/null 2>&1; echo PASS_MICRO_DONE
