#!/bin/bash
# 後退（スタック脱出）所要時間の掃引ハーネス。
#
# 後退は実走ではスタック時にしか起きず、1回の eval で観測できる回数が2回程度しかない。
# ここでは v_max をほぼ0にして車を意図的に止め、bt_navigator に本物のスタック検知
# → 脱出シーケンスを踏ませる。指令値は ros2 param で mpc_controller に流し込むので、
# 1つの dev セッションのまま何通りも測れる。
#
# 使い方: CMD="bash /aichallenge/utils/reverse_sweep.bash <v_max> <spd,accel> [<spd,accel> ...]"
set -u

NODE=/mpc_controller
VMAX_RUN="${1:?usage: reverse_sweep.bash <v_max_kmh> <spd,accel>...}"
shift

pset() { ros2 param set "$NODE" "$1" "$2" >/dev/null; }

for combo in "$@"; do
    spd="${combo%%,*}"
    acc="${combo##*,}"
    echo "===== SWEEP reverse_speed=${spd} reverse_accel=${acc} ====="
    pset reverse_speed "$spd"
    pset reverse_accel "$acc"

    # 車を止める。bt_navigator の stuck_speed_threshold=0.3m/s を下回れば 1.5s で検知する。
    pset v_max 0.5
    sleep 12

    # 脱出シーケンス（後退→前進）が終わるだけの余裕を取ってから速度を戻す。
    pset v_max "$VMAX_RUN"
    # 元の速度まで戻して次の測定位置まで走らせる。
    sleep 25
done

echo "===== SWEEP DONE ====="
