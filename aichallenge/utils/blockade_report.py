#!/usr/bin/env python3
"""blockade_sweep.bash の走行を「相手が止まっていた区間」ごとに採点する。

試行の境目はログではなく **V2X 上で相手が止まっていた区間** から取る。ログの
時刻合わせに依存しないので、録画開始とレース開始のずれ（実測34〜40秒）の影響を
受けない。

各試行について出すもの:
  到達      … 相手の手前 8m 以内に入った時刻（ここから詰まりが始まる）
  突破      … 相手を弧長で追い越した時刻。到達からの経過が「脱出所要」
  正味/走行 … 詰まっている間に実際に進んだ距離 ÷ 走った距離。1に近いほど前進、
              0 に近いほどその場で揺れている（レース25は 4.2/88.8 = 0.05 だった）
  後退最大  … その試行で1回の後退が到達した最大距離[m]

使い方:
    python3 blockade_report.py <run_dir>
"""
import glob
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course_map as cm  # noqa: E402

S, X, Y, PSI, K = cm.load_line()
CORNERS, KS = cm.find_corners(S, K)
ARRIVE_M = 8.0        # これ以内に近づいたら「到達」
RIVAL_STOP_MPS = 0.3  # 相手がこれ未満なら停止中とみなす
MIN_TRIAL_SEC = 10.0


def cname(s_):
    for n, (a, b) in enumerate(CORNERS, 1):
        if S[a] <= s_ <= S[b]:
            return f"T{n}"
    return "直線部"


def arclen(xs, ys):
    """弧長 s[m] を返す。

    ⚠️ 以前は周回数を数えて s + lap*L の累積値を返していたが、自車と相手で
    それぞれ独立に周回を数えるため、開始位置が違うと **周回オフセットが1周ぶん
    ずれる**。実測では相手との差が -858m / -1708m と出て、追い越し判定が全滅した。
    比較は下の gap_mod() で剰余を取って行う。
    """
    idx = np.array([int(np.argmin((X - a) ** 2 + (Y - b) ** 2)) for a, b in zip(xs, ys)])
    return S[idx], S[idx]


def gap_mod(s_rival, s_ego):
    """相手が自車の何m前か。周回を考慮し -L/2..+L/2 に収める。負なら後ろ。"""
    L = float(S[-1])
    d = (s_rival - s_ego) % L
    return np.where(d <= L / 2, d, d - L)


def load(run):
    f = sorted(glob.glob(f"{run}/d1/rosbag2_autoware/*.mcap"))
    if not f:
        return None
    from mcap_ros2.reader import read_ros2_messages
    t, x, y, v, V = [], [], [], [], {}
    for m in read_ros2_messages(f[0], topics=["/localization/kinematic_state",
                                              "/v2x/vehicle_positions"]):
        tt = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose.position
            t.append(tt), x.append(p.x), y.append(p.y)
            v.append(m.ros_msg.twist.twist.linear.x)
        else:
            for veh in m.ros_msg.vehicles:
                V.setdefault(veh.vehicle_id, []).append((tt, veh.position.x, veh.position.y))
    return np.array(t), np.array(x), np.array(y), np.array(v), V


def stopped_spans(tr, xr, yr):
    """相手が止まっていた区間 [(t0, t1), ...]。"""
    d = np.r_[0.0, np.hypot(np.diff(xr), np.diff(yr))]
    dt = np.r_[1.0, np.diff(tr)]
    sp = d / np.maximum(dt, 1e-3)
    slow = sp < RIVAL_STOP_MPS
    out, i = [], 0
    while i < len(slow):
        if slow[i]:
            k = i
            while k + 1 < len(slow) and slow[k + 1]:
                k += 1
            if tr[k] - tr[i] >= MIN_TRIAL_SEC:
                out.append((tr[i], tr[k]))
            i = k + 1
        else:
            i += 1
    return out


def main():
    run = sys.argv[1].rstrip("/")
    d = load(run)
    if d is None:
        print("mcap が無い")
        return
    t, x, y, v, V = d
    if "d2" not in V:
        print("V2X に d2 が居ない")
        return
    a = np.array(V["d2"])
    tr, xr, yr = a[:, 0], a[:, 1], a[:, 2]
    cg, sg = arclen(x, y)
    cr, sr = arclen(xr, yr)

    # 掃引した reverse_max_distance をログから拾う（試行の並びと対応づける）
    dists = []
    log = f"{run}/d1/autoware.log"
    if os.path.exists(log):
        for ln in open(log, errors="ignore"):
            m = re.search(r"REVERSE_MAX_DISTANCE was updated to '([\d.]+)'", ln)
            if m:
                dists.append(float(m.group(1)))

    # 【試行の切り出しは「止めた指令」から取る・2026-08-04 実測で修正】
    # 相手の停止だけで切ると、相手が自力で嵌まった区間まで拾う（実測: 掃引3回に対し
    # 6区間、しかも先頭は走行前の停車）。blockade_ctl.py は相手の hard_speed_limit を
    # 0.05 にして止め、終わったら戻すので、その指令が d2 のログに残る。これを使う。
    spans = []
    d2log = f"{run}/d2/autoware.log"
    if os.path.exists(d2log):
        pat = re.compile(r"\[(\d{10})\.(\d{3})")
        start = None
        for ln in open(d2log, errors="ignore"):
            m = pat.search(ln)
            if not m or "hard_speed_limit ->" not in ln:
                continue
            tt = int(m.group(1)) + int(m.group(2)) / 1000.0
            if "-> 0.05" in ln:
                start = tt
            elif start is not None:
                spans.append((start, tt))
                start = None
        if start is not None:
            spans.append((start, t[-1]))
    if not spans:
        spans = stopped_spans(tr, xr, yr)

    print(f"止めた試行 {len(spans)} 回"
          + (f" / 掃引値 {dists}" if dists else ""))
    print(f"\n{'#':>2} {'後退上限':>8} {'場所':>6} {'到達':>7} {'突破':>7} "
          f"{'脱出s':>6} {'正味/走行':>10} {'後退最大':>8}")
    for n, (t0, t1) in enumerate(spans):
        rival_s = float(np.interp(t0, tr, cr))
        m = (t >= t0) & (t <= t1)
        if m.sum() < 5:
            continue
        gap = gap_mod(rival_s, cg[m])
        near = np.where((gap > 0) & (gap < ARRIVE_M))[0]
        if len(near) == 0:
            print(f"{n+1:2d} {'-':>8} {'-':>6}  (この試行では相手に追いつかなかった)")
            continue
        tt = t[m][near[0]]
        arrive_i = int(np.searchsorted(t, tt))
        past = np.where(gap < -1.0)[0]
        broke = t[m][past[0]] - tt if len(past) else None
        seg = (t >= tt) & (t <= (t[m][past[0]] if len(past) else t1))
        travelled = float(np.hypot(np.diff(x[seg]), np.diff(y[seg])).sum())
        net = float(np.hypot(x[seg][-1] - x[seg][0], y[seg][-1] - y[seg][0])) if seg.sum() > 1 else 0.0
        ratio = net / travelled if travelled > 0.5 else float("nan")
        dd = dists[n] if n < len(dists) else float("nan")
        print(f"{n+1:2d} {dd:8.1f} {cname(sg[arrive_i]):>6} {tt-t[0]:7.1f} "
              f"{'-' if broke is None else f'{tt-t[0]+broke:7.1f}'} "
              f"{'未突破' if broke is None else f'{broke:6.1f}'} "
              f"{ratio:10.2f} {travelled:8.1f}")
    print("\n※ 正味/走行 が 0 に近い試行は、その場で揺れて前へ出られていない"
          "（レース25の実測は 4.2/88.8 = 0.05）")


if __name__ == "__main__":
    main()
