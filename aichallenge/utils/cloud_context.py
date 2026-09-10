"""クラウドの実レース（他チーム同乗）で、今日の処置が乗っている前提を測る（09-11 §110・利用者指示）。

前提 B  「遅い相手が居る」   … 前方 20 m 以内の相手が <3 / <5 m/s だった時間の割合（W1 の取り分が決勝に存在するか）
前提 D  「P4 が 91.5% 勝つ」 … 出走位置（t=0 の並び）と完走順（周回の通過で復元）の関係
前提 E  「壁型が対象」       … 脱出開始時の自車姿勢を占有格子で分類（壁型/その他の割合）
前提 F  「420 秒超は荒らしだけ」 … 我々の 6 周所要秒（周回線の通過時刻から）

⚠️ V2X には**自車が入らない**ので、自車は /localization/kinematic_state から取る。
⚠️ 周回は「スタート線（参照線 s=0 の点）を通過した回数」で数える近似。

使い方: python3 cloud_context.py <mcap> [<mcap> ...]  （対応する autoware(N).log が同じ場所にあれば E も出す）
"""
import collections
import os
import re
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image
from scipy.ndimage import distance_transform_edt

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
_line = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_S, _LX, _LY = _line[:, 0], _line[:, 1], _line[:, 2]
_occ = np.array(Image.open(ENV + "occupancy_grid_map.pgm")) < 128
_H, _W = _occ.shape
_RES, _OX, _OY = 0.1, 89608.69387016428, 43117.15165326744
_D = distance_transform_edt(~_occ) * _RES
_C = [(1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)]


def s_of(x, y):
    i = int(np.argmin((_LX - x) ** 2 + (_LY - y) ** 2))
    return float(_S[i])


def corner_min(x, y, yaw):
    cs, sn = np.cos(yaw), np.sin(yaw); m = 1e9
    for dx, dy in _C:
        px, py = x + dx * cs - dy * sn, y + dx * sn + dy * cs
        c = int(np.clip((px - _OX) / _RES, 0, _W - 1)); r = int(np.clip(_H - 1 - (py - _OY) / _RES, 0, _H - 1))
        m = min(m, float(_D[r, c]))
    return m


def laps_from_s(t, s, total=float(_S[-1])):
    """s が総周長の近くから 0 付近へ飛ぶ回数（スタート線の通過）とその時刻。"""
    cross = []
    for i in range(1, len(s)):
        if s[i - 1] > total * 0.8 and s[i] < total * 0.2:
            cross.append(t[i])
    return cross


def analyse(path):
    ego, riv = [], collections.defaultdict(list)
    with open(path, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        for sch, ch, msg, dec in rd.iter_decoded_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            t = msg.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                p = dec.pose.pose.position; q = dec.pose.pose.orientation
                yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                ego.append((t, p.x, p.y, yaw, dec.twist.twist.linear.x))
            else:
                for v in (getattr(dec, "vehicles", None) or []):
                    riv[str(v.vehicle_id)].append((t, v.position.x, v.position.y))
    if not ego:
        return None
    E = np.array(ego); t0 = E[0, 0]
    et, ex, ey, eyaw, ev = E[:, 0] - t0, E[:, 1], E[:, 2], E[:, 3], E[:, 4]
    es = np.array([s_of(x, y) for x, y in zip(ex[::5], ey[::5])]); et5 = et[::5]
    R = {k: np.array(v) for k, v in riv.items()}
    for k in R: R[k][:, 0] -= t0
    out = {"file": os.path.basename(path), "dur": float(et[-1])}
    # ---- F: 6 周所要秒
    cross = laps_from_s(et5, es)
    out["laps"] = len(cross)
    out["t_6laps"] = float(cross[5] - cross[0]) if len(cross) >= 6 else None
    # ---- D: 出走の並び（t=0 の s 順・大きい方が前）と、周回線の通過回数
    grid = {"ego": s_of(ex[0], ey[0])}
    for k, a in R.items():
        grid[k] = s_of(a[0, 1], a[0, 2])
    out["grid_order"] = sorted(grid, key=lambda z: -grid[z])   # 前→後
    lapc = {"ego": len(cross)}
    for k, a in R.items():
        ss = np.array([s_of(x, y) for x, y in zip(a[::5, 1], a[::5, 2])])
        lapc[k] = len(laps_from_s(a[::5, 0], ss))
    out["laps_by"] = lapc
    # ---- B: 前方 20 m 以内の相手が遅い時間の割合（自車が走行中 v>1 のとき）
    slow3 = slow5 = ahead = 0; n = 0
    band = collections.Counter()   # 前方の最寄り相手の速度帯（停止 / 這い / W1 の領域 / 同速寄り）
    for i in range(0, len(et), 5):
        if ev[i] < 1.0: continue
        n += 1
        se = s_of(ex[i], ey[i]); best = None
        for k, a in R.items():
            j = int(np.searchsorted(a[:, 0], et[i]))
            if j >= len(a): continue
            sr = s_of(a[j, 1], a[j, 2]); gap = (sr - se) % float(_S[-1])
            if 0 < gap <= 20.0:
                jj = min(j + 12, len(a) - 1)   # 約 1 秒後で速度
                spd = np.hypot(a[jj, 1] - a[j, 1], a[jj, 2] - a[j, 2]) / max(a[jj, 0] - a[j, 0], 1e-3)
                if best is None or gap < best[0]: best = (gap, spd)
        if best:
            ahead += 1
            if best[1] < 3.0: slow3 += 1
            if best[1] < 5.0: slow5 += 1
            sp = best[1]
            band["停止<0.5" if sp < 0.5 else "這い0.5-1.5" if sp < 1.5 else "★W1域1.5-5" if sp < 5.0 else "同速寄り>=5"] += 1
    out["B_ahead%"] = ahead / max(n, 1); out["B_slow3%"] = slow3 / max(n, 1); out["B_slow5%"] = slow5 / max(n, 1)
    out["B_band"] = {k: round(v / max(n, 1), 3) for k, v in band.items()}
    # ---- E: 脱出開始時の姿勢を分類（ログがあれば）
    log = re.sub(r"rosbag2_autoware(\(\d+\))\.mcap$", r"autoware\1.log", path)
    if os.path.exists(log):
        ESC = re.compile(r"\[(\d{10}\.\d+)\].*Escape started \(dir=\w+, streak=0\)")
        kinds = collections.Counter()
        for tt in ESC.findall(open(log, errors="ignore").read()):
            j = int(np.searchsorted(et, float(tt) - t0)) - 1
            if 0 <= j < len(et):
                kinds["wall" if corner_min(ex[j], ey[j], eyaw[j]) < 0.5 else "other"] += 1
        out["E_kinds"] = dict(kinds)
    return out


if __name__ == "__main__":
    for p in sys.argv[1:]:
        r = analyse(p)
        if not r: print(p, "読めない"); continue
        print(f"\n=== {r['file']}  {r['dur']:.0f}s  周回 {r['laps']}  6周所要 {r['t_6laps'] and round(r['t_6laps'],1)}")
        print(f"  D 出走の並び(前→後) {r['grid_order']}   周回数 {r['laps_by']}")
        print(f"  B 前方20m以内に相手 {r['B_ahead%']:.1%} / うち <3m/s {r['B_slow3%']:.1%} / <5m/s {r['B_slow5%']:.1%}  （走行中の時間比）")
        print(f"    速度帯（走行中の時間比） {r['B_band']}")
        if "E_kinds" in r: print(f"  E 脱出開始時の姿勢 {r['E_kinds']}")
