#!/bin/bash
# 「前を車に塞がれて詰まった状態」を決定論的に作り、そこから抜けられるかを掃引する。
#
# なぜ要るのか
# ------------
# 負けた2レース(25)(26)の損失はどちらも「前が詰まって出られない」ことだったが、
# ローカルにその再現手段が無かった:
#   ・make qualify CARS=3 … 同一クローン3台は隊列を組むだけでスタック0回
#   ・make overtake-ab   … 同一設定の2本で合計 420.6s/6件 と 521.4s/12件。
#                          ばらつきが効果量より大きく、A/B の判定に使えない
#   ・wedge_sweep.bash   … 壁に嵌める再現であって「車に塞がれる」再現ではない
# ここでは相手役(d2)の Pure Pursuit の上限速度を走行中に 0 にして、任意の地点で
# 動かない障害物に変える。相手が V2X に載ったまま止まるので、bt_navigator から見て
# 本番と同じ「前方に停止車が居る」状況になる。
#
# 前提: make overtake-ab で d1(自車) と d2(相手役 Pure Pursuit) が走っていること。
#       d2 を止めるには simple_pure_pursuit の hard_speed_limit が動的パラメータで
#       ある必要がある（2026-08-04 に onParam を追加）。
#
# 使い方:
#   CMD="bash /aichallenge/utils/blockade_sweep.bash <block_sec> <restore_mps> <dist>..."
#   例: block_sec=70, restore=3.89(=14km/h), reverse_max_distance を 3/5/8 で掃引
#       CMD="bash /aichallenge/utils/blockade_sweep.bash 70 3.89 3.0 5.0 8.0"
set -u

MPC=/mpc_controller
PP=/simple_pure_pursuit_node
BT=/planning/scenario_planning/bt_navigator_node
EGO_DOMAIN=1
RIVAL_DOMAIN=2

BLOCK_SEC="${1:?usage: blockade_sweep.bash <block_sec> <restore_mps> <reverse_max_distance>...}"
RESTORE="${2:?restore speed [m/s] for the rival}"
EGO_VMAX_KMH="${EGO_VMAX_KMH:-50.0}" # 戻す値。config.yaml の v_max と揃えること
shift 2

pset_ego() { env ROS_DOMAIN_ID=$EGO_DOMAIN ros2 param set "$1" "$2" "$3" >/dev/null; }
pset_rival() { env ROS_DOMAIN_ID=$RIVAL_DOMAIN ros2 param set "$1" "$2" "$3" >/dev/null; }

# 【相手が自力で動き出さないようにする】相手役にも bt_navigator が載っており
# （control_method に関わらず起動する）、止めると相手自身がスタック検知して脱出を
# 始めてしまう。実測: hard_speed_limit=0.05 にした 60秒後に相手が後退を開始した。
# 障害物として静止していてほしいので、相手側のスタック検知を無効化する。
env ROS_DOMAIN_ID=$RIVAL_DOMAIN ros2 param set "$BT" stuck_speed_threshold 0.0 >/dev/null
echo "----- rival stuck detection disabled -----"

for dist in "$@"; do
    echo "===== BLOCKADE reverse_max_distance=${dist} (block ${BLOCK_SEC}s) ====="
    pset_ego "$MPC" reverse_max_distance "$dist"

    # 【毎試行ごとに相手へ追いつき直す・2026-08-04 実測で修正】
    # 一度追い越すと以降の試行で相手が後ろになり、塞がれる状況を作れない。
    # ⚠️ 最初の版では「自車を 4km/h に落として相手に抜いてもらう」ようにしたが、
    # これは逆だった。実測では crawl 開始時点で相手が既に +8.2m 前におり、
    # 減速したせいで 229秒かけて +532.9m まで引き離しただけだった。
    # 自車のほうが速い（約7m/s 対 3.89m/s）ので、普通に走れば1周ごとに追いつく。
    # boost_permitted が false ＝前方15m以内に相手が居る、を合図にする。
    echo "----- waiting until we catch the rival -----"
    for _ in $(seq 1 150); do
        if [ "$(env ROS_DOMAIN_ID=$EGO_DOMAIN timeout 3 ros2 topic echo \
            /bt_navigator/boost_permitted --once --field data 2>/dev/null)" = "false" ]; then
            break
        fi
        sleep 1
    done

    # 相手を止める。ここから「前が塞がれている」区間が始まる。
    pset_rival "$PP" hard_speed_limit 0.05
    echo "----- rival stopped -----"
    sleep "$BLOCK_SEC"

    # 相手を戻してコースを空ける。
    pset_rival "$PP" hard_speed_limit "$RESTORE"
    echo "----- rival released -----"
    sleep 10
done

echo "===== BLOCKADE SWEEP DONE ====="
