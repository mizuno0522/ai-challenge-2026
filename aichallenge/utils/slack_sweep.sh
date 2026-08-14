#!/usr/bin/env bash
# スラック（コリドー違反のソフト制約）の重みを振って A/B する。
#
# SLACK_W は **Q[e_y] の倍率の基準値**（無次元）。bt_navigator が
#   実効倍率 = SLACK_W x (1 + 2*相手の読めなさ) / (1 + 0.3*(この先の幅 - 5))
# として配り、MPC が w = 実効倍率 x Q[e_y] を線形コストに入れる。
#
# 破る/破らないの分岐点は δ = 実効倍率 / 2 [m]。
#   実効 4 → 2.0m（コリドー半幅相当。ほぼ実行不能時のみ）
#   実効10 → 事実上「解けないときだけ」
#
# 使い方: bash aichallenge/utils/slack_sweep.sh 0.0 6.4 16 64
set -u
cd "$(dirname "$0")/../.." || exit 1
LEVELS=("$@")
[ ${#LEVELS[@]} -eq 0 ] && LEVELS=(0.0 6.4 16 64)
OUT=/tmp/slack_sweep_results.txt
: >"$OUT"

for W in "${LEVELS[@]}"; do
    echo "===== SLACK_W=$W を開始 $(date +%H:%M:%S) ====="
    make down >/dev/null 2>&1
    RIVAL_GHOST=traj_ghost_d3.csv RIVAL_SIMPLE=true SLACK_W="$W" \
        timeout 300 make overtake-ab >/dev/null 2>&1
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    echo "  log: $RUN"
    # レース終了（result-summary.json の出現）を待つ。上限 12 分。
    for _ in $(seq 1 144); do
        [ -f "$RUN/result-summary.json" ] && break
        sleep 5
    done
    make down >/dev/null 2>&1
    L="$RUN/d1/autoware.log"
    {
        echo "--- SLACK_W=$W  ($RUN)"
        echo "  実効倍率     : $(grep -o 'Q\[e_y\]x[0-9.]*' "$L" 2>/dev/null | tail -1)"
        echo "  スラック実測 : $(grep -o '🎲 スラック実測:.*' "$L" 2>/dev/null | tail -1)"
        echo "  後退回数     : $(grep -c '後退中' "$L" 2>/dev/null)"
        echo "  脱出サイクル : $(grep -o 'cycle=[0-9]*' "$L" 2>/dev/null | sed 's/cycle=//' | sort -n | tail -1)"
        echo "  QP緩和       : $(grep -c 'Relaxed safety margin' "$L" 2>/dev/null)"
        echo "  ego_lat最大  : $(grep -o 'ego_lat=[0-9.-]*' "$L" 2>/dev/null | sed 's/ego_lat=//' | tr -d '-' | sort -g | tail -1)"
        echo "  公式判定     : $(python3 -c "
import json,sys
try:
    d=json.load(open('$RUN/d1-result-details.json'))
    print(json.dumps({k:v for k,v in d.items() if k in ('laps','lap_count','penalty_by_kind','total_time','distance')},ensure_ascii=False))
except Exception as e: print('読めず:',e)
" 2>&1)"
    } | tee -a "$OUT"
done
echo
echo "===== まとめ ====="
cat "$OUT"
