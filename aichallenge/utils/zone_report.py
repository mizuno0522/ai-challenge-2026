#!/usr/bin/env python3
"""コースの特定区間を通過するのに何秒かかったかを、通過ごとに出す。

なぜ要るのか
------------
遭遇単位の指標（encounter_report.py）は「他車との絡み」を測る道具で、**壁で死ぬ**タイプの
損失を拾わない。race104 は T7出口〜T8 の **45m を通過するのに 30.8秒と121.8秒**かかり、
その45mだけでレースの31%を使ったが、相手は絡んでいなかった（単独の壁接触が起点）。
区間の通過時間は、その種の損失をレース単位に薄めずに数えられる唯一の量。

「魔のカーブ」T4 と「不治の病」T7/T8 の A/B はこの指標で見る:
    python3 aichallenge/utils/zone_report.py --zone 255 300 output/A1 output/A2 ...
    python3 aichallenge/utils/zone_report.py --ab noyaw output/A1 A2 vs yaw output/B1 B2

清走の通過時間（最小値）に対し、崩れた通過が何回・何秒あったかを見ること。
中央値だけ見ると、崩れが1回でも入った走行の情報が消える。
"""
import argparse
import glob
import math
import os
import statistics
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import course_map  # noqa: E402

SUDDEN_DV = -3.0   # [m/s] 0.5秒でこれ以上落ちたら急停止
SUDDEN_TO = 2.0    # [m/s] 落ちた先がこれ未満


def load(path):
    from mcap_ros2.reader import read_ros2_messages
    ego, others = [], {}
    for m in read_ros2_messages(
            path, topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
        t = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose.position
            ego.append((t, p.x, p.y, m.ros_msg.twist.twist.linear.x))
        else:
            for v in m.ros_msg.vehicles:
                others.setdefault(v.vehicle_id, []).append((t, v.position.x, v.position.y))
    ego.sort()
    for k in others:
        others[k].sort()
    return ego, others


def bags_of(target):
    if target.endswith('.mcap'):
        return [target]
    for pat in (f"{target}/d1/rosbag2_autoware/*.mcap", f"{target}/**/*.mcap"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits
    return []


def passes(bag, s0, s1, S, X, Y):
    """区間 [s0,s1] の通過ごとに (所要秒, 最低速度, 急停止件数, 他車最接近) を返す。"""
    ego, others = load(bag)
    if len(ego) < 100:
        return []
    t0 = ego[0][0]
    out, cur = [], None
    idx = {k: 0 for k in others}
    for i, (t, x, y, v) in enumerate(ego):
        s = S[int(np.argmin(np.hypot(X - x, Y - y)))]
        inside = s0 <= s <= s1
        if inside:
            near = 9e9
            for k, p in others.items():
                while idx[k] < len(p) - 1 and p[idx[k]][0] < t:
                    idx[k] += 1
                q = p[idx[k]]
                near = min(near, math.hypot(q[1] - x, q[2] - y))
            if cur is None:
                cur = dict(t0=t - t0, t1=t - t0, vmin=abs(v), sudden=0, near=near, vs=[])
            cur['t1'] = t - t0
            # 【最遅の瞬間の最接近で見る・2026-08-12】通過全体の最小距離を使うと、
            # 121秒かかった通過では途中で誰かが必ず8m以内に来るので「単独」が常に0になる。
            # 知りたいのは「止まっていたとき他車が居たか」なので、最低速度の瞬間で取る。
            if abs(v) < cur['vmin']:
                cur['vmin'] = abs(v)
                cur['near'] = near
            cur['vs'].append((t, abs(v)))
        else:
            if cur and cur['t1'] - cur['t0'] > 1.0:
                out.append(cur)
            cur = None
    if cur and cur['t1'] - cur['t0'] > 1.0:
        out.append(cur)
    for c in out:
        n = 0
        vs = c['vs']
        j = 0
        for a in range(len(vs)):
            j = max(j, a)
            while j < len(vs) - 1 and vs[j][0] - vs[a][0] < 0.5:
                j += 1
            if vs[j][1] - vs[a][1] < SUDDEN_DV and vs[j][1] < SUDDEN_TO:
                n += 1
        c['sudden'] = 1 if n else 0
        del c['vs']
    return out


def collect(targets, s0, s1, S, X, Y, show=True):
    allp = []
    for tgt in targets:
        for b in bags_of(tgt):
            ps = passes(b, s0, s1, S, X, Y)
            allp += ps
            if show:
                name = os.path.basename(os.path.dirname(os.path.dirname(b))) or b
                bad = [p for p in ps if p['t1'] - p['t0'] > 15]
                print(f"  {name}: 通過{len(ps)}回  "
                      f"崩れ(15秒超){len(bad)}回  "
                      f"合計{sum(p['t1'] - p['t0'] for p in ps):6.1f}s")
    return allp


def report(name, ps):
    print(f"\n===== {name}")
    if not ps:
        print("  通過なし")
        return
    d = [p['t1'] - p['t0'] for p in ps]
    bad = [p for p in ps if p['t1'] - p['t0'] > 15]
    solo = [p for p in bad if p['near'] > 8]
    print(f"  通過 {len(ps)}回  合計 {sum(d):.1f}s")
    print(f"  所要 最小 {min(d):5.1f}s  中央 {statistics.median(d):5.1f}s  最大 {max(d):6.1f}s")
    print(f"  **崩れ(15秒超) {len(bad)}回 / 計{sum(p['t1'] - p['t0'] for p in bad):.1f}s**"
          f"  うち他車8m超(=単独/壁) {len(solo)}回")
    print(f"  急停止を含む通過 {sum(p['sudden'] for p in ps)}回")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--zone', nargs=2, type=float, default=[255.0, 300.0],
                    metavar=('S0', 'S1'), help='区間[m]（既定は T7出口〜T8）')
    ap.add_argument('--ab', action='store_true', help='「名前 対象... vs 名前 対象...」')
    ap.add_argument('targets', nargs='+')
    a = ap.parse_args()
    S, X, Y, K, *_ = course_map.load_line()
    s0, s1 = a.zone
    print(f"区間 s={s0:.0f}-{s1:.0f}m")

    if not a.ab:
        report('全体', collect(a.targets, s0, s1, S, X, Y))
        return
    groups, cur = [], None
    for tok in a.targets:
        if tok in ('vs', '--'):
            cur = None
        elif cur is None:
            cur = [tok, []]
            groups.append(cur)
        else:
            cur[1].append(tok)
    if len(groups) != 2:
        ap.error('--ab は「名前 対象... vs 名前 対象...」で指定すること')
    res = []
    for nm, tg in groups:
        print(f'読み込み [{nm}]:')
        ps = collect(tg, s0, s1, S, X, Y)
        res.append((nm, ps))
        report(nm, ps)
    (na, pa), (nb, pb) = res
    f = lambda ps: (len([p for p in ps if p['t1'] - p['t0'] > 15]),           # noqa: E731
                    sum(p['t1'] - p['t0'] for p in ps if p['t1'] - p['t0'] > 15))
    ba, sa = f(pa)
    bb, sb = f(pb)
    print(f"\n===== {na} → {nb}")
    print(f"  崩れ回数   {ba} → {bb}   （通過 {len(pa)} / {len(pb)} 回中）")
    print(f"  崩れ秒数   {sa:.0f}s → {sb:.0f}s")
    print(f"  区間合計   {sum(p['t1'] - p['t0'] for p in pa):.0f}s → "
          f"{sum(p['t1'] - p['t0'] for p in pb):.0f}s")


if __name__ == '__main__':
    main()
