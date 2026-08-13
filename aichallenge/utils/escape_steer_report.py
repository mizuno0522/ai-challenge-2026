#!/usr/bin/env python3
"""脱出の **前進フェーズ** で舵がいくら出ているかを、ヨー誤差で層別して出す。

なぜ要るのか（2026-08-13）
--------------------------
脱出まわりの既存指標（🧭打ち切り回数 / 後退した時間の割合）は
`escape_forward_steer_open_deg` の効果を**一切拾わない**。あれは前進フェーズの
舵の上限を開くパラメータで、打ち切り回数にも後退時間にも出ないため。

従来の実装は前進フェーズの舵上限を開く条件が 60度固定で、それ未満は
reverse_steer_max(0.15rad = 8.6度) に飽和していた。race125 の実測:

    ヨー誤差 10-20度 (22件)  |舵指令| 中央 0.150rad   実車速 中央 -0.03
    ヨー誤差 20-45度 (24件)  |舵指令| 中央 0.150rad   実車速 中央 +0.03

＝ ずれ角によらず 8.6度で頭打ち。利用者の目視報告「バックした後ステアリングを切れば
復帰できるのに、再度まっすぐ壁に追突する」と一致する。

**読み方**: ヨー誤差 20-45度の |舵| 中央が 0.150 のままなら未発火。
効果の議論はそこで打ち切ること（発火0回のものを議論する罠を何度も踏んでいる）。

⚠️ /control/command/control_cmd は mcap_ros2 では復号できない（IDL スキーマのため
DecoderNotFoundError になる）。CDR を直接読む: 4バイトのカプセル化ヘッダを飛ばし、
offset 16 が steering_tire_angle(float32)、offset 32/36 が speed/acceleration。

使い方:
    python3 aichallenge/utils/escape_steer_report.py output/20260813-101900
    python3 aichallenge/utils/escape_steer_report.py output/A output/B   # 並べて比較
"""
import bisect
import glob
import math
import os
import re
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import course_map  # noqa: E402

# 脱出の前進フェーズのログ行。後退フェーズは 🔙 で出るので混ざらない。
FWD_LINE = re.compile(r'\[(\d+\.\d+)\].*🆘 スタック脱出中')
BANDS = ((0, 10), (10, 20), (20, 45), (45, 90), (90, 180))
CAPPED = 0.150   # reverse_steer_max。ここに張り付いていたら未発火


def logs_of(target):
    if target.endswith('.log'):
        return [target]
    for pat in (f"{target}/d1/autoware.log", f"{target}/**/autoware.log"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits
    return []


def bag_of(target):
    if target.endswith('.mcap'):
        return target
    for pat in (f"{target}/d1/rosbag2_autoware/*.mcap", f"{target}/**/*.mcap"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits[0]
    return None


def load_cmd(bag):
    """control_cmd を CDR から直接読む。(t, steer, speed, accel)。"""
    from mcap.reader import make_reader
    out = []
    with open(bag, "rb") as f:
        for _s, _c, msg in make_reader(f).iter_messages(
                topics=["/control/command/control_cmd"]):
            d = msg.data[4:]
            steer, = struct.unpack_from("<f", d, 16)
            speed, accel = struct.unpack_from("<ff", d, 32)
            out.append((msg.log_time / 1e9, steer, speed, accel))
    out.sort()
    return out


def load_ego(bag):
    from mcap_ros2.reader import read_ros2_messages
    out = []
    for m in read_ros2_messages(bag, topics=["/localization/kinematic_state"]):
        p = m.ros_msg.pose.pose.position
        q = m.ros_msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        out.append((m.log_time_ns / 1e9, p.x, p.y, m.ros_msg.twist.twist.linear.x, yaw))
    out.sort()
    return out


def report(target):
    logs = logs_of(target)
    bag = bag_of(target)
    if not logs or not bag:
        print(f"### {target}: ログか bag が見つからない")
        return
    S, X, Y, _psi, _k = course_map.load_line()
    psi = np.arctan2(np.gradient(Y, S), np.gradient(X, S))
    cmd = load_cmd(bag)
    ego = load_ego(bag)
    if not cmd or not ego:
        print(f"### {target}: トピックが空")
        return
    ct = [c[0] for c in cmd]
    et = [e[0] for e in ego]

    times = []
    for path in logs:
        for line in open(path, errors="replace"):
            m = FWD_LINE.search(line)
            if m:
                times.append(float(m.group(1)))

    rows = []
    for t in times:
        k = min(bisect.bisect(et, t), len(ego) - 1)
        _t, x, y, v, yaw = ego[k]
        i = int(np.argmin(np.hypot(X - x, Y - y)))
        dy = abs(math.degrees((yaw - psi[i] + math.pi) % (2 * math.pi) - math.pi))
        j = min(bisect.bisect(ct, t), len(cmd) - 1)
        rows.append((dy, abs(cmd[j][1]), v))

    print(f"### {os.path.basename(os.path.normpath(target))}  前進フェーズ {len(rows)}件")
    if not rows:
        print("   （脱出が起きていない。清走なら正常）")
        return
    a = np.array(rows)
    print(f"{'ヨー誤差':>12}{'件数':>6}{'|舵|中央':>10}{'|舵|p90':>9}"
          f"{'0.15張り付き':>13}{'実車速中央':>11}")
    for lo, hi in BANDS:
        m = (a[:, 0] >= lo) & (a[:, 0] < hi)
        if m.sum() < 2:
            continue
        pinned = np.mean(np.abs(a[m, 1] - CAPPED) < 0.005)
        print(f"{lo:6d}-{hi:3d}度{m.sum():6d}{np.median(a[m, 1]):10.3f}"
              f"{np.percentile(a[m, 1], 90):9.3f}{100 * pinned:12.0f}%{np.median(a[m, 2]):11.2f}")
    mid = (a[:, 0] >= 20) & (a[:, 0] < 45)
    if mid.sum() >= 2:
        med = np.median(a[mid, 1])
        verdict = "**発火している**" if med > CAPPED + 0.005 else "⚠️ 未発火（0.150に張り付き）"
        print(f"   → ヨー誤差20-45度の|舵|中央 {med:.3f}rad  {verdict}")


def main():
    targets = sys.argv[1:]
    if not targets:
        sys.exit(__doc__)
    for t in targets:
        report(t)


if __name__ == "__main__":
    main()
