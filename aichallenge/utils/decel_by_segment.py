#!/usr/bin/env python3
"""急減速（衝突）の件数を、処置区間と対照区間に分けて数える。

なぜ区間で分けるか
------------------
2026-08-14、参照線を s=34.9-62.9 で壁から 0.35m 離した（cd8c6f9）。
直したのはそこ**だけ**なので、未処置の s=277-281 / s=321-339 が
**内蔵の対照群**になる。
    ①だけ減って②が変わらない → 効果はずらしによるもの
    ①②が揃って減る           → 別要因（ビルド差・季節変動）を疑う
n が小さくてもこの対照は効く。

前処理（明示）:
    ・/localization/kinematic_state（30Hz）
    ・急減速 = v>7m/s から 0.8秒以内に v<4m/s
    ・s は参照線への最近傍で決める
    ⚠️ 例外を握り潰さない。読めなかった bag は理由つきで数える
       （握り潰して「0件」を出すと『起きていない』と誤読する。2026-08-14 に踏んだ）
"""
import argparse, collections, glob, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course_map
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

TREAT = [(30, 50)]
CTRL = [(270, 290), (315, 345)]


def inseg(s, segs):
    return any(a <= s <= b for a, b in segs)


def scan(bag, S, P, vhi, vlo, win):
    hits = []
    prev = None
    with open(bag, "rb") as f:
        for rec in make_reader(f, decoder_factories=[DecoderFactory()]) \
                .iter_decoded_messages(topics=["/localization/kinematic_state"]):
            m = rec[-1]
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            v = abs(m.twist.twist.linear.x)
            p = m.pose.pose.position
            if prev and 0 < t - prev[0] < win and prev[1] > vhi and v < vlo:
                i = int(np.argmin((P[:, 0] - p.x) ** 2 + (P[:, 1] - p.y) ** 2))
                hits.append(float(S[i]))
            prev = (t, v)
    return hits


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--vhi", type=float, default=7.0)
    ap.add_argument("--vlo", type=float, default=4.0)
    ap.add_argument("--win", type=float, default=0.8)
    a = ap.parse_args()

    S, X, Y, PSI, K = course_map.load_line()
    P = np.stack([X, Y], 1)

    agg = collections.defaultdict(lambda: [0, 0, 0, 0])   # ①処置 ②対照 その他 走行数
    errs = collections.Counter()
    locs = collections.defaultdict(list)
    for ln in open(a.manifest):
        if ln.startswith("#"):
            continue
        f = ln.split("\t")
        if len(f) < 3:
            continue
        arm, run = f[0], f[1]
        bags = glob.glob(f"output/{run}/d1/rosbag2_autoware/*.mcap")
        if not bags:
            errs[f"{arm}:bag無し"] += 1
            continue
        try:
            hits = scan(bags[0], S, P, a.vhi, a.vlo, a.win)
        except Exception as e:                              # noqa: BLE001
            errs[f"{arm}:{type(e).__name__}"] += 1
            continue
        agg[arm][3] += 1
        for s in hits:
            locs[arm].append(s)
            if inseg(s, TREAT):
                agg[arm][0] += 1
            elif inseg(s, CTRL):
                agg[arm][1] += 1
            else:
                agg[arm][2] += 1

    print(f"急減速 = v>{a.vhi} から {a.win}s 以内に v<{a.vlo}")
    print(f"  ①処置区間 {TREAT}   ②対照区間 {CTRL}\n")
    print(f"{'arm':4s}{'走行':>5s}{'①処置':>8s}{'②対照':>8s}{'その他':>8s}"
          f"{'①/走行':>9s}{'②/走行':>9s}")
    for arm in sorted(agg):
        t, c, o, n = agg[arm]
        print(f"{arm:4s}{n:5d}{t:8d}{c:8d}{o:8d}{t/max(n,1):9.2f}{c/max(n,1):9.2f}")
    if errs:
        print(f"\n  ⚠️ 読めなかった走行: {dict(errs)}  ← 0件と混同しないこと")
    for arm in sorted(locs):
        if locs[arm]:
            print(f"  {arm} の発生 s: "
                  + " ".join(f"{x:.0f}" for x in sorted(locs[arm])[:25]))


if __name__ == "__main__":
    main()
