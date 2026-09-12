#!/bin/bash
# 安全ゲート 6 シーン一括（gate all）を P4gates_v2 profile で、既定 対 D4b 案F の 2 腕（ABAB）で走らせる（09-13・利用者指示）。
# 結果: output/gate_<arm>_<ts>/safety-gate-result.json（gate.sh は LOG_DIR へ cd する）。マニフェスト output/gate_ab.manifest。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
ROUNDS=${ROUNDS:-2}; MANIFEST=${MANIFEST:-output/gate_ab.manifest}; DEADLINE=${DEADLINE:-900}
run_one() { # arm extra_env
    local arm=$1 extra=$2 RUN LD start
    make down >/dev/null 2>&1; docker rm -f $(docker ps -aq --filter name=autoware-command-run) >/dev/null 2>&1; sleep 5
    RUN="gate_${arm}_$(date +%Y%m%d-%H%M%S)"; LD="/output/${RUN}"; mkdir -p "output/${RUN}"
    ( set -a; source aichallenge/utils/gates_p4v2.env; set +a; export $extra
      make LOG_DIR="$LD" SIM_MODE="gate all" simulator autoware-simulator >"output/${RUN}/launch.log" 2>&1 )
    start=$(date +%s)
    while true; do
        f="output/${RUN}/safety-gate-result.json"
        if [ -f "$f" ] && python3 -c "import json,sys;d=json.load(open('$f'));sys.exit(0 if str(d.get('gate_arg'))=='all' and len(d.get('tests') or [])>=6 else 1)" 2>/dev/null; then break; fi
        [ $(($(date +%s)-start)) -gt "$DEADLINE" ] && { echo "  !! deadline $arm $RUN"; break; }
        sleep 10
    done
    sleep 3; make down >/dev/null 2>&1
    local res; res=$(python3 -c "
import json;d=json.load(open('output/${RUN}/safety-gate-result.json'));ts=d.get('tests') or []
print('all_passed=%s '%d.get('all_passed')+' '.join('%s:%s'%(t.get('name') or t.get('test') or i, 'P' if t.get('passed') else 'F') for i,t in enumerate(ts)))" 2>/dev/null || echo "no-result")
    printf '%s\t%s\t%s\n' "$arm" "$RUN" "$res" >>"$MANIFEST"; echo "  -> $arm $RUN $res"
}
for _ in $(seq 1 "$ROUNDS"); do
    run_one base "GATE_AB=base"
    run_one d4b "MPPI_ARC_STEP=0.10 MPPI_ARC_V_FLOOR=0.3 MPPI_ARC_DT_MAX=0.15"
done
echo GATE_AB_DONE
