#!/usr/bin/env python3
"""追い越し区間で**車が動かなくなる**エピソードを特定し、原因を切り分ける。

なぜ要るのか
------------
[[overtake_segment_is_slow_in_both_arms]] で、BT が追い越しモードだった区間の
速度が base 2.68 / mppi 2.29 m/s しかない（上位チームの追走中は 7.2-8.2）と分かった。
その内訳を実加速度で割ると:

    指令に1m/s以上届いていない時間のうち
      全開で加速中(>0.30m/s²)   base 58% / mppi 47%  ← 物理どおり。問題ではない
      **ほぼ動かない(-0.1..0.30) base 38% / mppi 36%**  ← ここが本丸
      減速している(<-0.1)       base  4% / mppi 16%

「ほぼ動かない」の正体を、**壁 / 相手 / それ以外**へ分類する。

切り分けの根拠
--------------
- 最寄り他車が遠い（既定 8m 超）のに動かない → 相手ではない ＝ 壁か路面
  （[[wall_contact_pin_is_the_unmeasured_bucket]] と同じ判定）
- 占有格子から左右の余裕を実測し、自車の横位置と突き合わせる
  ⚠️ 占有格子は車体幅ぶん膨らませてあるので、実クリアランスは約0.9m引いた値
     （`course_map.wall_distance` のコメント）

使い方:
    python3 aichallenge/utils/overtake_pin_report.py output/20260812-204643
    python3 aichallenge/utils/overtake_pin_report.py output/A output/B --list
"""
import argparse
import glob
import math
import os
import re
import statistics
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import course_map                                    # noqa: E402
from encounter_report import Frenet, load_bag        # noqa: E402

LINE = re.compile(
    r"\[(?P<t>1[0-9]{9}\.[0-9]+)\].*?📤 出力: 出所=(?P<src>\S+?)\s"
    r"v_traj=[0-9.]+→(?P<cmd>[0-9.]+)m/s"
    r".*?実車速=(?P<v>-?[0-9.]+)m/s\s+blocking_gap=(?P<gap>-?[0-9.]+)")

OVERTAKE = "🔄Overtake"
SHORTFALL = 1.0    # [m/s] 指令にこれ以上届いていない
PIN_ACC = 0.30     # [m/s^2] 実加速度がこれ未満なら「動けていない」
PIN_SEC = 1.0      # [s] これだけ続いたらエピソードとして数える
ALONE_M = 8.0      # [m] 最寄り他車がこれより遠ければ「相手のせいではない」


def parse_log(path):
    rows = []
    with open(path, errors="ignore") as f:
        for ln in f:
            m = LINE.search(ln)
            if not m:
                continue
            src = m.group("src").split("\x1b")[0]
            while src.endswith(")") and src.count(")") > src.count("("):
                src = src[:-1]
            rows.append((float(m.group("t")), src, float(m.group("v")),
                         float(m.group("gap")), float(m.group("cmd"))))
    return rows


def pin_episodes(rows):
    """🔄Overtake 中で「指令に届かず、かつ加速もしていない」連続区間。

    ⚠️ 3条件すべてが要る。初版は指令との比較を落としていて、**コーナーで
       目標速度まで落ちているだけの区間**を「動けない」と数えていた
       （余裕が中央4.54mある地点が並んだので気付いた）:
         1. 出所が 🔄Overtake（評価したい区間）
         2. 指令に SHORTFALL 以上届いていない（＝出したいのに出ていない）
         3. 実加速度が PIN_ACC 未満（＝物理どおりの加速遅れではない）
    """
    out, cur = [], None
    for (ta, sa, va, ga, ca), (tb, _, vb, _, _) in zip(rows, rows[1:]):
        dt = tb - ta
        if not (0.3 < dt < 1.5) or not sa.startswith(OVERTAKE):
            if cur:
                out.append(cur)
                cur = None
            continue
        acc = (vb - va) / dt
        pinned = (ca - va >= SHORTFALL) and acc < PIN_ACC
        if pinned:
            if cur is None:
                cur = dict(t0=ta, t1=tb, vs=[va], gaps=[ga], cmds=[ca])
            else:
                cur["t1"] = tb
                cur["vs"].append(va)
                cur["gaps"].append(ga); cur["cmds"].append(ca)
        elif cur:
            out.append(cur)
            cur = None
    if cur:
        out.append(cur)
    return [e for e in out if e["t1"] - e["t0"] >= PIN_SEC]


def ego_track(bag):
    """bag から自車の (t, x, y, v) を取る。encounter_report と同じ読み方。"""
    ego, others = load_bag(bag)
    return ego, others


def annotate(eps, ego, others, fr, img, meta):
    """各エピソードに位置・壁の余裕・最寄り他車を付ける。"""
    if not ego:
        return
    T = np.array([e[0] for e in ego])
    for e in eps:
        # ログの t は ROS 時刻、bag も同じ時計。中央時刻で引く
        tm = 0.5 * (e["t0"] + e["t1"])
        j = int(np.clip(np.searchsorted(T, tm), 0, len(ego) - 1))
        t, x, y, v = ego[j]
        s, off = fr.project(x, y)
        e["s"], e["off"] = s, off
        # 最寄り他車（同時刻）
        near = float("inf")
        for pts in others.values():
            if not pts:
                continue
            R = np.array([p[0] for p in pts])
            k = int(np.clip(np.searchsorted(R, t), 0, len(pts) - 1))
            near = min(near, math.hypot(pts[k][1] - x, pts[k][2] - y))
        e["near"] = near
        # 参照線上の同地点で左右の空き（占有格子）。⚠️ 膨張ぶん約0.9mを引くと実クリアランス
        i = int(np.argmin(np.abs(fr.S - s)))
        psi = np.array([fr.PSI[i]])
        xs, ys = np.array([fr.X[i]]), np.array([fr.Y[i]])
        e["room_l"] = float(course_map.wall_distance(img, meta, xs, ys, psi, +1)[0])
        e["room_r"] = float(course_map.wall_distance(img, meta, xs, ys, psi, -1)[0])
        # 自車が寄っている側の残り余裕
        e["side_room"] = (e["room_l"] - off) if off >= 0 else (e["room_r"] + off)


def logs_of(t):
    if t.endswith(".log"):
        return [t]
    return sorted(glob.glob(f"{t}/d1/autoware.log")) or \
        sorted(glob.glob(f"{t}/autoware.log"))


def bags_of(t):
    for pat in (f"{t}/d1/rosbag2_autoware/*.mcap", f"{t}/**/*.mcap"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits
    return []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("targets", nargs="+")
    ap.add_argument("--list", action="store_true", dest="show_list")
    a = ap.parse_args()

    fr = Frenet()
    img, meta = course_map.load_map()
    allep = []
    for tgt in a.targets:
        lg = logs_of(tgt)
        bg = bags_of(tgt)
        if not lg:
            print(f"  ⚠️ log 無し: {tgt}")
            continue
        rows = parse_log(lg[0])
        eps = pin_episodes(rows)
        if bg:
            ego, others = ego_track(bg[0])
            annotate(eps, ego, others, fr, img, meta)
        tot = (rows[-1][0] - rows[0][0]) if rows else 0.0
        pin = sum(e["t1"] - e["t0"] for e in eps)
        print(f"  {os.path.basename(tgt)}: 動けないエピソード {len(eps)}件 "
              f"計 {pin:.0f}s （記録 {tot:.0f}s の {100*pin/max(tot,1):.1f}%）")
        allep += eps

    if not allep:
        print("\n該当なし")
        return

    named = [e for e in allep if "near" in e]
    print(f"\n===== 追い越し中に動けなかったエピソード {len(allep)}件 "
          f"計 {sum(e['t1']-e['t0'] for e in allep):.0f}s")
    if not named:
        print("  （bag が無いので位置の切り分けはできない）")
        return

    alone = [e for e in named if e["near"] > ALONE_M]
    close = [e for e in named if e["near"] <= ALONE_M]
    print(f"  最寄り他車 >{ALONE_M:.0f}m（＝相手のせいではない）: {len(alone)}件 "
          f"計 {sum(e['t1']-e['t0'] for e in alone):.0f}s")
    print(f"  最寄り他車 <={ALONE_M:.0f}m（相手が絡む）        : {len(close)}件 "
          f"計 {sum(e['t1']-e['t0'] for e in close):.0f}s")

    if a.show_list:
        print(f"\n  {'t0':>7}{'長さ':>6}{'s':>7}{'横位置':>7}{'最寄り':>7}"
              f"{'左空き':>7}{'右空き':>7}{'寄側余裕':>9}")
        for e in sorted(named, key=lambda z: -(z["t1"] - z["t0"]))[:25]:
            print(f"  {e['t0'] % 100000:7.1f}{e['t1']-e['t0']:6.1f}{e['s']:7.1f}"
                  f"{e['off']:+7.2f}{e['near']:7.1f}{e['room_l']:7.2f}"
                  f"{e['room_r']:7.2f}{e['side_room']:9.2f}")

    print("\n  --- 場所の集中 ---")
    hist = {}
    for e in named:
        k = int(e["s"] // 20) * 20
        hist[k] = hist.get(k, 0.0) + (e["t1"] - e["t0"])
    for k, v in sorted(hist.items(), key=lambda kv: -kv[1])[:8]:
        print(f"    s={k:3d}-{k+20:3d}m  {v:5.1f}s")

    print("\n  --- 寄っている側の残り余裕（占有格子。実クリアランスは約0.9m引く）---")
    sr = sorted(e["side_room"] for e in named)
    print(f"    中央 {sr[len(sr)//2]:.2f}m   最小 {sr[0]:.2f}m   "
          f"1.0m未満 {sum(1 for x in sr if x < 1.0)}/{len(sr)}件")
    print(f"    ＝ 実クリアランス換算の中央 {sr[len(sr)//2]-0.9:+.2f}m")
    off = [abs(e["off"]) for e in named]
    print(f"  --- 動けなくなった時の |横位置| 中央 {statistics.median(off):.2f}m ---")


if __name__ == "__main__":
    main()
