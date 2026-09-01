#!/usr/bin/env python3
"""ピット（安全ゲート 3 の領域）の占有格子と距離場を LiDAR から作る（2026-09-02）。

    python3 aichallenge/utils/pit_map.py <bag のあるディレクトリ> [--save]

【なぜ要るか】レース用の占有格子 `env/final_ver3/occupancy_grid_map.pgm` は
**Y 43117.2 以上しか無く**、gate3 の成功判定の箱（Y 43115.4-43118.9）はほぼ範囲外。
しかも**ピット出口 (89665.8, 43124.0) は `occ=True`（壁扱い）**。
＝ レース用 MPPI の SDF から見るとピットは丸ごと壁で、経路を引く土台が無い。

⚠️ **地図が無いまま経路点（`MPPI_PIT_WPS`）を引かないこと**（09-02 に一度その順序で失敗した）。
   先にここでピットの形を測り、通れる幅を確かめてから引く。

【作り方】`/sensing/lidar/scan`（2D LaserScan）を `/localization/kinematic_state` の姿勢で
地図座標へ展開し、0.1 m 格子に貯めて `HITS` 発以上を障害物とする。
⚠️ 自己位置に誤差があると壁が二重になるので、**停止中のスキャンほど信用できる**。
   `--moving-only` を付けなければ全時刻を使う。
"""
import glob, math, os, sys
import numpy as np

RES = 0.10
HITS = 3            # このセルにこの数以上当たったら障害物（単発の外れ値を落とす）
BOX = [(89651.05, 43118.86), (89649.75, 43116.57),
       (89656.03, 43115.42), (89654.75, 43117.60)]   # gate3 の成功判定の箱（地図座標）
START = (89665.83, 43124.01)                          # ピット出口（発進点）


def read_bag(d):
    """(traj, scans) を返す。traj = [t, x, y, yaw, v]。"""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    bags = sorted(glob.glob(os.path.join(d, "**", "*.mcap"), recursive=True))
    if not bags:
        return None, None
    traj, scans = [], []
    for b in bags:
        with open(b, "rb") as fh:
            r = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, ch, raw, msg in r.iter_decoded_messages(
                    topics=["/localization/kinematic_state", "/sensing/lidar/scan"]):
                t = raw.log_time / 1e9
                if ch.topic.endswith("kinematic_state"):
                    p, q = msg.pose.pose.position, msg.pose.pose.orientation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
                    traj.append((t, p.x, p.y, yaw, msg.twist.twist.linear.x))
                else:
                    scans.append((t, msg.angle_min, msg.angle_increment,
                                  np.asarray(msg.ranges, dtype=float), msg.range_max))
    return np.array(traj) if traj else None, scans


def cloud(traj, scans, moving_only=False):
    pts = []
    for t, amin, ainc, rng, rmax in scans:
        k = int(np.argmin(np.abs(traj[:, 0] - t)))
        if abs(traj[k, 0] - t) > 0.2:
            continue
        if moving_only and abs(traj[k, 4]) < 0.1:
            continue
        ex, ey, eyaw = traj[k, 1], traj[k, 2], traj[k, 3]
        ang = amin + ainc * np.arange(len(rng))
        ok = np.isfinite(rng) & (rng > 0.3) & (rng < min(rmax, 40.0))
        a = ang[ok] + eyaw
        d = rng[ok]
        pts.append(np.c_[ex + d * np.cos(a), ey + d * np.sin(a)])
    return np.vstack(pts) if pts else np.empty((0, 2))


def build(pts, x0=89640.0, x1=89674.0, y0=43108.0, y1=43132.0):
    from scipy.ndimage import distance_transform_edt
    W, H = int((x1 - x0) / RES), int((y1 - y0) / RES)
    m = (pts[:, 0] >= x0) & (pts[:, 0] < x1) & (pts[:, 1] >= y0) & (pts[:, 1] < y1)
    cnt = np.zeros((H, W), int)
    np.add.at(cnt, (((pts[m, 1] - y0) / RES).astype(int),
                    ((pts[m, 0] - x0) / RES).astype(int)), 1)
    occ = cnt >= HITS
    return occ, distance_transform_edt(~occ) * RES, (x0, y0)


def clr_fn(dist, org):
    x0, y0 = org
    H, W = dist.shape

    def f(x, y):
        c = int(np.clip((x - x0) / RES, 0, W - 1))
        r = int(np.clip((y - y0) / RES, 0, H - 1))
        return float(dist[r, c])
    return f


def main(d, save=False, moving_only=False):
    traj, scans = read_bag(d)
    if traj is None:
        print(f"bag が無い: {d}"); return
    print(f"軌跡 {len(traj)} 点 / スキャン {len(scans)} 本 / {traj[-1,0]-traj[0,0]:.1f} 秒")
    print(f"  発進 ({traj[0,1]:.2f}, {traj[0,2]:.2f}) yaw {math.degrees(traj[0,3]):+.1f}°"
          f"  終了 ({traj[-1,1]:.2f}, {traj[-1,2]:.2f})")
    print(f"  走った範囲 X {traj[:,1].min():.1f}〜{traj[:,1].max():.1f}"
          f"  Y {traj[:,2].min():.1f}〜{traj[:,2].max():.1f}")
    if not scans:
        print("⚠️ LiDAR のスキャンが無い（GATE_LIDAR=cpu で走らせたか確認）"); return
    pts = cloud(traj, scans, moving_only)
    occ, dist, org = build(pts)
    f = clr_fn(dist, org)
    bc = (float(np.mean([b[0] for b in BOX])), float(np.mean([b[1] for b in BOX])))
    print(f"  点 {len(pts)}  占有セル {occ.sum()}")
    print(f"  発進点の空き {f(*START):.2f} m   箱の中心 ({bc[0]:.1f},{bc[1]:.1f}) の空き {f(*bc):.2f} m")
    print("\n=== 空き（m）行=Y-43000 列=X-89600  '.'=0 ===")
    xs = np.arange(89646, 89670, 1.5)
    ys = np.arange(43112, 43128, 1.0)
    print("      " + "".join(f"{x-89600:6.0f}" for x in xs))
    for y in ys[::-1]:
        row = f"{y-43000:6.1f}"
        for x in xs:
            v = f(x, y)
            row += f"{v:6.2f}" if v > 0 else "     ."
        print(row)
    if save:
        out = os.path.join(d, "pit_map.npz")
        np.savez_compressed(out, dist=dist, occ=occ, org=np.array(org), res=RES, traj=traj)
        print(f"\n保存: {out}")


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    main(a[0] if a else "output/gate3_lidar_bag",
         save="--save" in sys.argv, moving_only="--moving-only" in sys.argv)
