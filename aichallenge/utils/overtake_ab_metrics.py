#!/usr/bin/env python3
"""追い越しの A/B を、周回タイムではなく「詰まっている時間」と「横に出られたか」で比べる。

なぜ周回タイムで見ないのか
--------------------------
2026-08-04 の実測では、レース484.8秒のうち256秒(53%)が v<3m/s で、そのうち179秒が
追い越しモード中だった。周回タイムはこの詰まりの合計でしかなく、しかも相手の挙動で
大きくぶれる。効いたかどうかは
  ・指令した横オフセットのうち何割を実際に実現したか（実現率）
  ・相手との実横差が必要分(1.45m)に届いた割合
  ・v<3m/s の秒数
で見るほうが直接的で、ばらつきも小さい。

使い方:
    python3 overtake_ab_metrics.py <run_dir> [<run_dir> ...]
"""
import glob
import os
import re
import sys

import numpy as np

PAT_T = re.compile(r"\[(\d{10})\.(\d{3})")
PAT_OT = re.compile(
    r"🔄 Overtaking\. offset (-?[\d.]+)/(-?[\d.]+)m \(ego_lat_from_base=(-?[\d.]+)m, "
    r"front_lat=(-?[\d.]+)m")
PAT_LAP = re.compile(r"Lap (\d+) completed! Lap time: ([\d.]+)")
PAT_HZ = re.compile(r"Ave: ([\d.]+) Hz")
NEED_SEP = 1.45


def load_speed(run):
    f = sorted(glob.glob(f"{run}/d1/rosbag2_autoware/*.mcap"))
    if not f:
        return None, None
    from mcap_ros2.reader import read_ros2_messages
    t, v = [], []
    try:
        for m in read_ros2_messages(f[0], topics=["/localization/kinematic_state"]):
            t.append(m.log_time_ns / 1e9)
            v.append(m.ros_msg.twist.twist.linear.x)
    except Exception:
        return None, None
    return np.asarray(t), np.asarray(v)


def analyse(run):
    log = f"{run}/d1/autoware.log"
    if not os.path.exists(log):
        return None
    tgt, ego, front, hz = [], [], [], []
    laps, n_viable, n_decline, n_mode = [], 0, 0, 0
    for ln in open(log, errors="ignore"):
        o = PAT_OT.search(ln)
        if o:
            tgt.append(float(o.group(2)))
            ego.append(float(o.group(3)))
            front.append(float(o.group(4)))
        if "🟢 追い越し可能" in ln:
            n_viable += 1
        if "着手見送り" in ln:
            n_decline += 1
        if "追い越しモードへ" in ln:
            n_mode += 1
        m = PAT_LAP.search(ln)
        if m:
            laps.append(float(m.group(2)))
        h = PAT_HZ.search(ln)
        if h:
            hz.append(float(h.group(1)))

    t, v = load_speed(run)
    slow = lost = np.nan
    if t is not None and len(t) > 1:
        dt = np.r_[np.diff(t), 0]
        slow = float(dt[v < 3.0].sum())
        lost = float(t[-1] - t[0])

    tgt, ego, front = map(np.asarray, (tgt, ego, front))
    big = np.abs(tgt) > 0.3 if len(tgt) else np.zeros(0, bool)
    return dict(
        run=os.path.basename(run),
        laps=len(laps), total=sum(laps), best=min(laps) if laps else np.nan,
        viable=n_viable, decline=n_decline, mode=n_mode,
        ot_ticks=len(tgt),
        realise=float(np.median(ego[big] / tgt[big])) if big.sum() else np.nan,
        sep=float(np.median(np.abs(ego[big] - front[big]))) if big.sum() else np.nan,
        sep_ok=float((np.abs(ego[big] - front[big]) >= NEED_SEP).mean() * 100)
        if big.sum() else np.nan,
        slow=slow, wall=lost,
        hz=float(np.median(hz)) if hz else np.nan,
    )


def main():
    rows = [r for r in (analyse(a.rstrip("/")) for a in sys.argv[1:]) if r]
    if not rows:
        print("解析できる run が無い")
        return
    hdr = (f"{'run':>16} {'周':>3} {'合計s':>7} {'最速':>6} {'🟢':>5} {'見送':>5} "
           f"{'OTモード':>7} {'実現率':>6} {'横差m':>6} {'1.45達成%':>9} "
           f"{'v<3s':>6} {'Hz':>5}")
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        print(f"{r['run']:>16} {r['laps']:3d} {r['total']:7.1f} {r['best']:6.1f} "
              f"{r['viable']:5d} {r['decline']:5d} {r['mode']:7d} "
              f"{r['realise']:6.2f} {r['sep']:6.2f} {r['sep_ok']:9.0f} "
              f"{r['slow']:6.0f} {r['hz']:5.1f}")
    print("\n※ Hz が 30 未満の run は、制御周期が落ちて壁ペナルティを作っているので比較に使わない")


if __name__ == "__main__":
    main()
