#!/usr/bin/env python3
"""クラウドの mcap から、サロゲートの検算・相手再生に使う時系列を npz へ抜く。

    python3 extract_race.py <run.mcap> <out.npz>

npz の中身（全部 float64・時刻は bag 先頭からの秒）:
    ego_t, ego_x, ego_y, ego_yaw, ego_v           自車（/localization/kinematic_state）
    cmd_t, cmd_steer, cmd_v, cmd_acc              指令（/control/command/control_cmd）
    riv_t  (N,)  riv_xy (N, M, 2)                  相手（/v2x/vehicle_positions・M 台・自車スロットは除く）
    riv_ids (M,)
⚠️ v2x は自車も含む配列で来る。自車は「自車位置に最も近いスロット」で除く（毎サンプル判定）。
"""
import math, struct, sys
import numpy as np
from mcap_ros2.reader import read_ros2_messages


def main(src, dst):
    ego, cmd, riv = [], [], []
    for m in read_ros2_messages(src, topics=["/localization/kinematic_state",
                                             "/v2x/vehicle_positions"]):
        t = m.log_time_ns / 1e9
        top = m.channel.topic
        if top.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            ego.append((t, p.position.x, p.position.y, yaw, m.ros_msg.twist.twist.linear.x))
        else:
            riv.append((t, [(v.vehicle_id, v.position.x, v.position.y) for v in m.ros_msg.vehicles]))
    # control_cmd は IDL スキーマで mcap_ros2 が復号できない → CDR を直読み
    # （events.py と同じオフセット: steer@20, speed@36, accel@40）
    from mcap.reader import make_reader
    with open(src, "rb") as f:
        for _, _, rec in make_reader(f).iter_messages(topics=["/control/command/control_cmd"]):
            d = rec.data
            if len(d) >= 44:
                cmd.append((rec.log_time / 1e9,
                            struct.unpack_from("<f", d, 20)[0],
                            struct.unpack_from("<f", d, 36)[0],
                            struct.unpack_from("<f", d, 40)[0]))
    cmd.sort()
    ego = np.array(ego)
    t0 = ego[0, 0]
    cmd = np.array(cmd)
    # 相手: 自車スロットを毎サンプル除く
    ids = sorted({vid for _, vs in riv for vid, _, _ in vs})
    ex, ey = ego[:, 1], ego[:, 2]
    et = ego[:, 0]
    riv_t, riv_xy = [], []
    for t, vs in riv:
        k = np.searchsorted(et, t)
        k = min(max(k, 0), len(et) - 1)
        # ノードと同じ: 自車から 0.5m 以内のスロットだけを自車として除く（v2x に自車が無い bag もある）
        row = {vid: (x, y) for vid, x, y in vs if math.hypot(x - ex[k], y - ey[k]) > 0.5}
        riv_t.append(t - t0)
        riv_xy.append([row.get(vid, (np.nan, np.nan)) for vid in ids if True])
    # 単独走行（eval）は ids が空で 1 次元になるので (N,0,2) に整形する（harshness 等の単独指標のため）
    riv_xy = np.array(riv_xy, dtype=float).reshape(len(riv_t), len(ids), 2)      # (N, len(ids), 2)  自車スロットは NaN
    # 自車 id は「常に NaN の列」ではなく「ほぼ常に NaN」の列。その列は落とす。
    keep = [j for j in range(len(ids)) if np.isfinite(riv_xy[:, j, 0]).mean() > 0.5]
    riv_xy = riv_xy[:, keep, :]
    riv_ids = np.array([str(ids[j]) for j in keep])
    np.savez(dst,
             ego_t=ego[:, 0] - t0, ego_x=ego[:, 1], ego_y=ego[:, 2], ego_yaw=ego[:, 3], ego_v=ego[:, 4],
             cmd_t=cmd[:, 0] - t0, cmd_steer=cmd[:, 1], cmd_v=cmd[:, 2], cmd_acc=cmd[:, 3],
             riv_t=np.array(riv_t), riv_xy=riv_xy, riv_ids=riv_ids, t0=t0)
    print(f"{dst}: ego {len(ego)} cmd {len(cmd)} rivals {riv_xy.shape} ids {riv_ids} span {ego[-1,0]-t0:.1f}s")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
