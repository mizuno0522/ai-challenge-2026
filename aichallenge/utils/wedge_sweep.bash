#!/bin/bash
# 本物の「壁に嵌まる」状況を作って後退距離を掃引する。
#
# v_max を落とすだけの停車では壁が無いので「どれだけ下がれば抜けられるか」は測れない。
# bt_navigator の debug_force_offset はベース軌道を丸ごと横にずらして publish するので、
# 大きく振れば車は壁へ向かって走り、実際に嵌まる。嵌まったら offset を戻し、
# bt_navigator 本来のスタック検知→脱出シーケンスを走らせて所要時間を測る。
#
# 使い方: CMD="bash /aichallenge/utils/wedge_sweep.bash <offset_m> <dist> [<dist> ...]"
set -u

MPC=/mpc_controller
BT=/planning/scenario_planning/bt_navigator_node
OFFSET="${1:?usage: wedge_sweep.bash <offset_m> <reverse_max_distance>...}"
shift

for dist in "$@"; do
    echo "===== WEDGE reverse_max_distance=${dist} (force_offset=${OFFSET}) ====="
    ros2 param set "$MPC" reverse_max_distance "$dist" >/dev/null

    # 壁へ寄せる。ここで実際に接触・スタックする。
    ros2 param set "$BT" debug_force_offset "$OFFSET" >/dev/null
    sleep 14

    # 軌道を正規へ戻し、脱出シーケンスに任せる。
    ros2 param set "$BT" debug_force_offset 0.0 >/dev/null
    sleep 30
done

echo "===== WEDGE SWEEP DONE ====="
