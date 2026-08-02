#!/usr/bin/env python3
"""壁ペナルティを「発生位置」と「直前に何をしていたか」で分類する。

なぜ要るのか
------------
これまで壁ペナルティは総数でしか見ておらず、どこで・なぜ当たったかを分けていな
かった。2026-08-03 に位置別で見たところ 26件中 7件(27%) が s=150〜170 に集中し、
一方で最も狭い終盤ヘアピン(s=326, 壁まで0.88m)は 1件(4%) しか無かった。
**狭さは主因ではない**。だとすれば原因は「その区間に入る直前の状態」にある。

線を外へ寄せる対策は清走のタイムに直結する（連勝中の構成を動かすことになる）ので、
先に「直前に追い越し・復帰・オフセット保持があったか」を切り分ける。

使い方:
    python3 wall_penalty_report.py output/20260802-*/
"""
import glob, json, os, re, sys
import numpy as np

E = os.path.join(os.path.dirname(__file__),
                 "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")

# 直前この秒数の間に出ていたログで分類する
WINDOW_SEC = 3.0
MARKERS = [
    ("追い越し中",   ["🔄 Overtaking"]),
    ("復帰中",       ["スタック脱出", "スタックを検知"]),
    ("繋ぎ経路",     ["繋ぐ経路を出す"]),
    ("車間追従",     ["車間追従"]),
    ("緊急停止",     ["緊急停止", "🐌"]),
]


def load_line():
    t = np.loadtxt(E + "traj_mincurv_opt2.csv", delimiter=",", skiprows=1)
    return t[:, 0], t[:, 1], t[:, 2]


def result_path(run):
    for p in (f"{run}/d1-result-details.json", f"{run}/d1/d1-result-details.json"):
        if os.path.exists(p):
            return p
    return None


def analyse(run, S, X, Y):
    rp = result_path(run)
    if not rp:
        return []
    d = json.load(open(rp))
    ev = [e for e in d.get("penalty_events", []) if e["kind"] == "wall"]
    if not ev:
        return []
    f = sorted(glob.glob(f"{run}/d1/rosbag2_autoware/*.mcap"))
    if not f:
        return []
    from mcap_ros2.reader import read_ros2_messages
    ts, pos = [], []
    try:
        for m in read_ros2_messages(f[0], topics=["/localization/kinematic_state"]):
            ts.append(m.log_time_ns / 1e9)
            p = m.ros_msg.pose.pose.position
            pos.append((p.x, p.y))
    except Exception:
        return []
    if not ts:
        return []
    t0 = ts[0]

    log = f"{run}/d1/autoware.log"
    lines = []
    if os.path.exists(log):
        pat = re.compile(r"\[(\d{10})\.(\d{3})")
        for ln in open(log, errors="ignore"):
            m = pat.search(ln)
            if m:
                lines.append((int(m.group(1)) + int(m.group(2)) / 1000.0, ln))

    out = []
    for e in ev:
        tw = t0 + e["race_time"]
        k = min(range(len(ts)), key=lambda i: abs(ts[i] - tw))
        px, py = pos[k]
        j = int(np.argmin((X - px) ** 2 + (Y - py) ** 2))
        tags = set()
        for t, ln in lines:
            if tw - WINDOW_SEC <= t <= tw:
                for name, keys in MARKERS:
                    if any(kk in ln for kk in keys):
                        tags.add(name)
        out.append((float(S[j]), e["duration"], tags or {"清走"}))
    return out


def main():
    S, X, Y = load_line()
    rows = []
    for run in sys.argv[1:]:
        rows += analyse(run.rstrip("/"), S, X, Y)
    if not rows:
        print("壁ペナルティが見つからない")
        return
    print(f"壁ペナルティ {len(rows)} 件\n")
    print(f"{'s[m]':>6} {'秒':>5}  直前3秒の状態")
    for s, dur, tags in sorted(rows):
        print(f"{s:6.0f} {dur:5.1f}  {' / '.join(sorted(tags))}")

    from collections import Counter
    print("\n■ 直前の状態別")
    c = Counter()
    for _, _, tags in rows:
        c[" / ".join(sorted(tags))] += 1
    for k, n in c.most_common():
        print(f"  {n:3d}件 ({100*n/len(rows):3.0f}%)  {k}")

    print("\n■ 位置別（20m 区切り）")
    b = Counter(int(s // 20) * 20 for s, _, _ in rows)
    for k in sorted(b):
        print(f"  s={k:3d}-{k+19:3d}: {'█'*b[k]} {b[k]}")


if __name__ == "__main__":
    main()
