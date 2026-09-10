#!/bin/bash
# 楔の姿勢から始めて脱出だけを繰り返す ABBA ハーネス（M2 の土俵・2026-09-10 §102.26/§102.39）。
#
# 【なぜ要るか】M2（壁型のときだけ後退の舵を戻す）の効果を見るには**壁型の脱出が 166 件/腕**要る
# （壁型の脱出時間 sd 7.6 秒・効果 20% から逆算）。`duel4` は 1 台 0.3 件/レースしか出さず、
# 32 レースでも 13-27 件＝**6 倍不足**（§102.26）。楔の姿勢に直接置けば 1 試行 30-60 秒で払える。
#
# 【シナリオ】`aichallenge/stuck_scen/*.yaml`（68 本・クラウド log の「スタックを検知」時刻の
# **5 m 手前**に置く＝車が自分で楔に入っていく）。`stuck.sh` が `--scenario` で起動する。
# ⚠️ 楔の姿勢に**直接**置くと壁と重なって AWSIM に押し出される恐れがあるので、この形を使う。
#
# 【測るもの】ログから「脱出の発火」と「発火から 10 m 離れるまでの秒数」。
# 判定は `wedge_ab_report.py`（型で絞って中央値を比べる）。
#
# ⚠️ 1 試行ずつ down するので、**同時起動は禁止**（`duel4` と重ねない）。
#
# 使い方:
#   ARM_A="" ARM_B="MPPI_ESCAPE_REV_DIR=0.3 MPPI_WEDGE_REV_KINDS=wall MPPI_WEDGE_CLASSIFY=1" \
#     ROUNDS=3 aichallenge/utils/wedge_ab.sh
#   ROUNDS=n は「68 本を n 巡」。各腕 68×n 試行。⚠️ 壁型は全部ではないので、
#   166 件/腕 に届くかは最初の 1 巡の型の内訳を見てから決める。
set -u
cd /home/mizuno/aichallenge-racingkart || exit 1
ARM_A=${ARM_A:-}
ARM_B=${ARM_B:-}
ROUNDS=${ROUNDS:-1}
SCEN_DIR=${SCEN_DIR:-aichallenge/stuck_scen}
MANIFEST=${MANIFEST:-output/wedge_ab.manifest}
DEADLINE=${DEADLINE:-90}          # 1 試行の上限[s]。シナリオ側の timeoutSeconds より少し長く
LIMIT=${LIMIT:-0}                 # >0 でシナリオ数を絞る（煙試験用）

mapfile -t SCENS < <(ls "$SCEN_DIR"/*.yaml | xargs -n1 basename | sed 's/\.yaml$//' | grep -v '^cal' | sort)
[ "$LIMIT" -gt 0 ] && SCENS=("${SCENS[@]:0:$LIMIT}")
[ -f "$MANIFEST" ] || : >"$MANIFEST"
echo "manifest: $MANIFEST  シナリオ ${#SCENS[@]} 本 × ABBA×${ROUNDS} 巡 ＝ 各腕 $(( ${#SCENS[@]} * ROUNDS )) 試行"

run_one() { # $1 = arm 名, $2 = env 文字列, $3 = シナリオ名
    local arm=$1 envs=$2 scen=$3 RUN LD start
    make down >/dev/null 2>&1
    docker compose -p 1 down --remove-orphans >/dev/null 2>&1
    sleep 5
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"
    LOG_DIR=$LD SIM_MODE="stuck ${scen}" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    # shellcheck disable=SC2086  # 腕は「VAR=値 …」の列＝意図的な語分割
    (env $envs LOG_DIR="$LD" ROS_DOMAIN_ID=1 RUN_MODE=awsim-no-viz \
        docker compose -p 1 up -d autoware) >/dev/null 2>&1
    sleep 22
    # ⚠️ `--scenario` モードの AWSIM は `/admin/awsim/start` を**購読しない**ので、
    #    `ros2 topic pub -1` が「購読者待ち」で永久にハングする（09-11 01:12 に踏んだ）。
    #    `--start-mode off` で即開始させるので開始要求は要らない。保険で timeout を掛ける。
    timeout 20 make awsim-request-start >/dev/null 2>&1 || true
    start=$(date +%s)
    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 5
    done
    sleep 5
    make down >/dev/null 2>&1
    printf '%s\t%s\t%s\n' "$arm" "$RUN" "$scen" >>"$MANIFEST"
    echo "  -> ${arm} ${scen} ${RUN}"
}

for _ in $(seq 1 "$ROUNDS"); do
    for scen in "${SCENS[@]}"; do
        # ABBA を**シナリオ内**で組む（シナリオごとの難易度差を対で相殺する）
        run_one A "$ARM_A" "$scen"
        run_one B "$ARM_B" "$scen"
        run_one B "$ARM_B" "$scen"
        run_one A "$ARM_A" "$scen"
    done
done
echo WEDGE_AB_DONE
