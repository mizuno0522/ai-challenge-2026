#!/usr/bin/env python3
"""クラウド実走ログから対戦相手の走りを取り出し、経路CSVにする（ゴースト相手）。

なぜ要るのか
------------
ローカルの対戦相手は自分と同じスタックなので、こちらが抜く前に自滅する。
2026-08-02 の検証では測定を6回やり直し、3回は人手で車を動かしてもらう羽目になった。
原因はすべて「相手が壁に嵌まって止まり、こちらがその後ろで詰まる」で、**本番では
起きない状況を測っていた**。本番で全員が苦労しているのは「相手に詰まって抜けない」
ことなので、そこを再現できないと攻略の検証ができない。

クラウドの rosbag には /v2x/vehicle_positions で他車(d2,d3)の位置が入っている。
これを走行ラインと速度プロファイルに直し、ローカルの相手役に追わせる。

使い方:
    python3 extract_ghost.py '~/ダウンロード/rosbag2_autoware(18).mcap' --id d2 \
        -o .../env/final_ver3/traj_ghost_d2.csv
"""
import argparse, math, os
import numpy as np
from mcap_ros2.reader import read_ros2_messages


def load_track(path, vehicle_id):
    """(t, x, y) の時系列を取り出す。"""
    rows = []
    for m in read_ros2_messages(path, topics=["/v2x/vehicle_positions"]):
        msg = m.ros_msg
        arr = getattr(msg, "vehicles", None) or getattr(msg, "positions", None) or []
        for v in arr:
            vid = getattr(v, "vehicle_id", getattr(v, "id", None))
            if vid != vehicle_id:
                continue
            p = getattr(v, "position", v)
            rows.append((m.log_time_ns / 1e9, float(p.x), float(p.y)))
    return np.array(rows) if rows else None


def to_path(track, resample_m=1.0, smooth=5):
    """時系列 -> 等間隔の経路 + 速度プロファイル。

    V2X の位置は粗く量子化されているので、まず移動平均で均してから等間隔化する。
    速度は元の時系列の距離/時間から出し、経路の弧長へ写す。
    """
    t, x, y = track[:, 0], track[:, 1], track[:, 2]
    # 停止して同じ点に留まる区間は経路にならないので落とす
    keep = np.concatenate([[True], (np.hypot(np.diff(x), np.diff(y)) > 1e-3)])
    t, x, y = t[keep], x[keep], y[keep]
    if len(x) < 20:
        raise SystemExit("点が少なすぎる（この車両はほとんど動いていない）")
    k = np.ones(smooth) / smooth
    xs = np.convolve(x, k, mode="same")
    ys = np.convolve(y, k, mode="same")
    xs[:smooth], ys[:smooth] = x[:smooth], y[:smooth]
    xs[-smooth:], ys[-smooth:] = x[-smooth:], y[-smooth:]

    ds = np.concatenate([[0.0], np.hypot(np.diff(xs), np.diff(ys))])
    s = np.cumsum(ds)
    dt = np.concatenate([[1e-3], np.diff(t)])
    v_raw = np.clip(ds / np.maximum(dt, 1e-3), 0.0, 15.0)
    v_raw = np.convolve(v_raw, np.ones(9) / 9, mode="same")

    # 【1周に切り出す】ログは複数周ぶんが繋がっている。経路が自分自身と重なると
    # Pure Pursuit の最寄り点探索が別の周へ飛ぶので、1周ぶんだけ使う。
    # 100m 以上走ったあとで開始点の 8m 以内へ戻った所を1周の終わりとする。
    d0 = np.hypot(xs - xs[0], ys - ys[0])
    lap_end = len(s) - 1
    for i in range(len(s)):
        if s[i] > 100.0 and d0[i] < 8.0:
            lap_end = i
            break
    s, xs, ys, v_raw = s[:lap_end + 1], xs[:lap_end + 1], ys[:lap_end + 1], v_raw[:lap_end + 1]

    su = np.arange(0.0, s[-1], resample_m)
    xu = np.interp(su, s, xs)
    yu = np.interp(su, s, ys)
    vu = np.interp(su, s, v_raw)

    psi = np.arctan2(np.gradient(yu), np.gradient(xu))
    dpsi = np.unwrap(psi)
    kappa = np.gradient(dpsi) / np.maximum(np.gradient(su), 1e-6)
    kappa = np.clip(np.convolve(kappa, np.ones(5) / 5, mode="same"), -0.5, 0.5)
    return su, xu, yu, psi, kappa, vu


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--id", default="d2")
    ap.add_argument("--resample", type=float, default=1.0)
    # 【速度の下限・2026-08-02】記録の先頭はグリッド待ちで 0.03m/s しかなく、
    # そのまま再生すると相手役が発進せず、その後ろで自車も動けない。
    # 「遅い相手に詰まる」を再現したいのであって「止まった相手」ではない。
    ap.add_argument("--v-min", type=float, default=1.5,
                    help="ゴーストの速度の下限[m/s]。0 で無効")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--format", choices=["generator", "mpc"], default="generator",
                    help="generator=simple_trajectory_generator 形式 / mpc=MPCの参照線形式")
    a = ap.parse_args()
    tr = load_track(os.path.expanduser(a.bag), a.id)
    if tr is None:
        raise SystemExit(f"{a.id} が見つからない")
    s, x, y, psi, kappa, v = to_path(tr, a.resample)
    if a.v_min > 0.0:
        v = np.maximum(v, a.v_min)
    if a.format == "generator":
        # simple_trajectory_generator が読む形式（クォータニオン + 速度）
        with open(a.out, "w") as f:
            f.write("x,y,z,x_quat,y_quat,z_quat,w_quat,speed\n")
            for i in range(len(s)):
                qz, qw = math.sin(psi[i] / 2.0), math.cos(psi[i] / 2.0)
                f.write(f"{x[i]:.6f},{y[i]:.6f},0.0,0.0,0.0,{qz:.9f},{qw:.9f},"
                        f"{v[i]:.4f}\n")
    else:
        with open(a.out, "w") as f:
            f.write("s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2\n")
            for i in range(len(s)):
                f.write(f"{s[i]:.7f},{x[i]:.7f},{y[i]:.7f},{psi[i]:.7f},"
                        f"{kappa[i]:.7f},{v[i]:.7f},0.0\n")
    print(f"{a.id}: {len(tr)}サンプル -> {len(s)}点 / {s[-1]:.1f}m")
    print(f"  速度 中央 {np.median(v):.2f} 最大 {v.max():.2f} m/s")
    print(f"  出力 {a.out}")


if __name__ == "__main__":
    main()
