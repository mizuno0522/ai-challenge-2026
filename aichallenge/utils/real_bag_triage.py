"""実機 rosbag が届いた瞬間に最初に流す一次確認（09-10 前倒しで作成・走行ゼロ）。

【なぜ来る前に書くか】bag は 9/10 配布予定で、解析枠は 45 分しか置いていない。
来てから読み手を書くと**枠が丸ごと執筆に食われる**。到着即 1 コマンドにしておく。

【何を答えるか】実機の bag に**何が入っているか分からない**（SIM の output/*.mcap と
トピック集合が違う可能性が高い）。憶測で解析器を書くのではなく、
  ① bag の実際のトピック目録（型・件数・Hz・時間長）
  ② 我々の 44 本の解析道具のうち **どれがこの bag で動くか／動かないか**
  ③ 実機でしか取れない一次量（舵の実効ゲインと遅れ・速度・V2X の有無）
を出す。②があるので「動かない道具を走らせて空の表を読む」事故が起きない。

使い方:  python3 real_bag_triage.py <bag.mcap ...>
"""
import collections, glob, os, re, sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

HERE = os.path.dirname(os.path.abspath(__file__))
# SIM にしか無いもの。②の判定用ではなく「実機だと確認したい」項目。
SIM_ONLY = ("/awsim/status", "/awsim/cmd")


def inventory(path):
    """トピック -> (型, 件数, 最初, 最後)"""
    inv = {}
    with open(path, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        for sch, ch, msg in rd.iter_messages():
            e = inv.get(ch.topic)
            t = msg.log_time * 1e-9
            if e is None:
                inv[ch.topic] = [sch.name if sch else "?", 1, t, t]
            else:
                e[1] += 1
                e[3] = t
    return inv


def tools_needing():
    """解析道具 -> それが読むトピック集合（ソースから静的に拾う）。"""
    need = {}
    for f in sorted(glob.glob(os.path.join(HERE, "*.py"))):
        txt = open(f, errors="ignore").read()
        if "make_reader" not in txt or os.path.basename(f) == "real_bag_triage.py":
            continue
        tp = set(re.findall(r'["\'](/[A-Za-z0-9_/]+)["\']', txt))
        # 明らかにトピックでないもの（パス）を落とす
        tp = {x for x in tp if not x.startswith(("/home", "/tmp", "/output", "/aichallenge/"))
              or x.startswith("/aichallenge/obj")}
        if tp:
            need[os.path.basename(f)] = tp
    return need


def steer_gain_and_lag(path):
    """実機の「ワイヤ指令 → 実現」の静ゲインと遅れ。SIM では 0.515 / 0.25 s。

    ⚠️ 実機で違えば MPPI のロールアウトが丸ごとずれる（steer_realize_gain / steer_tau）。
    ここは実機 bag でしか測れない**唯一の一次量**なので必ず出す。
    """
    import struct

    import numpy as np
    ct, cs, tt, tv, tw = [], [], [], [], []
    with open(path, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = None
        for sch, ch, msg in rd.iter_messages(
                topics=["/control/command/control_cmd", "/localization/kinematic_state"]):
            t = msg.log_time * 1e-9
            if ch.topic.endswith("control_cmd"):
                ct.append(t); cs.append(struct.unpack_from("<f", msg.data, 20)[0])
            else:
                if dec is None:
                    dec = DecoderFactory().decoder_for("cdr", sch)
                d = dec(msg.data)
                tt.append(t); tv.append(d.twist.twist.linear.x)
                tw.append(d.twist.twist.angular.z)
    if len(ct) < 50 or len(tt) < 50:
        return None
    L = 1.087
    ct, cs = np.array(ct), np.array(cs); o = np.argsort(ct); ct, cs = ct[o], cs[o]
    tt, tv, tw = np.array(tt), np.array(tv), np.array(tw)
    o = np.argsort(tt); tt, tv, tw = tt[o], tv[o], tw[o]
    def fit(mask, s, realized):
        if mask.sum() < 30:
            return None
        g = float(np.sum(s[mask] * realized[mask]) / np.sum(s[mask] ** 2))
        resid = realized[mask] - g * s[mask]
        var = float(np.sum((realized[mask] - realized[mask].mean()) ** 2))
        r2 = 1.0 - float(np.sum(resid ** 2)) / var if var > 0 else float("nan")
        return g, r2, int(mask.sum())

    best = None
    for lag in np.arange(0.0, 0.61, 0.05):
        s = np.interp(tt - lag, ct, cs)
        moving = (tv > 3.0) & (np.abs(s) > 0.05)
        realized = np.arctan(tw * L / np.maximum(tv, 1e-3))
        r = fit(moving, s, realized)
        if r and (best is None or r[1] > best[2]):
            best = (float(lag), r[0], r[1], r[2])
    if best is None:
        return None
    # ★速度帯ごとに分ける。⚠️ 実現角は atan(w*L/v) なので **v が小さいほど推定が壊れる**。
    #   09-10 に safety gate の bag（低速主体）で 1-3 m/s 0.228 / 6.5-12 m/s 0.492 と出た。
    #   単一の数字は速度構成の平均でしかない＝**低速の bag だと不当に小さく出る**。
    lag = best[0]
    s = np.interp(tt - lag, ct, cs)
    realized = np.arctan(tw * L / np.maximum(tv, 1e-3))
    bands = []
    for lo, hi in ((1.0, 3.0), (3.0, 5.0), (5.0, 6.5), (6.5, 12.0)):
        m = (tv >= lo) & (tv < hi) & (np.abs(s) > 0.05)
        bands.append((lo, hi, fit(m, s, realized)))
    return best, bands


def main(paths):
    need = tools_needing()
    for path in paths:
        inv = inventory(path)
        dur = max((e[3] - e[2]) for e in inv.values()) if inv else 0.0
        print(f"\n{'='*72}\n=== {path}   {dur:.1f} s   トピック {len(inv)} 本")
        print(f"{'トピック':46s} {'件数':>7s} {'Hz':>6s}  型")
        for tp, (ty, n, t0, t1) in sorted(inv.items()):
            hz = n / (t1 - t0) if t1 > t0 else 0.0
            print(f"  {tp:44s} {n:7d} {hz:6.1f}  {ty}")

        print("\n--- ① SIM 専用トピックの有無（実機なら**無い**のが正しい・合格線 6 ②）")
        for tp in SIM_ONLY:
            print(f"  {tp:30s} {'★ある（SIM の bag かも）' if tp in inv else '無い ✅'}")

        print("\n--- ② この bag で動く／動かない解析道具")
        have = set(inv)
        ok, ng = [], []
        for f, tp in sorted(need.items()):
            miss = sorted(t for t in tp if t not in have)
            (ng if miss else ok).append((f, miss))
        print(f"  動く {len(ok)} 本: {' '.join(f for f, _ in ok)}")
        print(f"  ★動かない {len(ng)} 本（下は欠けているトピック）:")
        for f, miss in ng:
            print(f"    {f:30s} 欠: {' '.join(miss)}")

        print("\n--- ③ 実機でしか測れない一次量: 舵の実効ゲインと遅れ")
        r = steer_gain_and_lag(path)
        if r is None:
            print("    測れない（control_cmd か kinematic_state が足りない）")
        else:
            (lag, g, r2, n), bands = r
            print(f"    遅れ {lag:.2f} s   全体ゲイン {g:.3f}   R^2 {r2:.3f}   n={n}")
            print("    速度帯ごと（★読むのはここ）:")
            hi_band = None
            for lo, hbi, b in bands:
                if b is None:
                    print(f"      v {lo:4.1f}-{hbi:4.1f} m/s   標本不足")
                    continue
                gg, rr, nn = b
                print(f"      v {lo:4.1f}-{hbi:4.1f} m/s   ゲイン {gg:.3f}  R^2 {rr:.3f}  n={nn}")
                if lo >= 6.5:
                    hi_band = gg
            print("    ⚠️ **全体ゲインを読むな**。実現角は atan(w*L/v) なので v が小さいほど")
            print("       推定が壊れる（09-10・safety gate の bag で 1-3 m/s 0.228 対 6.5-12 m/s 0.492）。")
            print("       単一の数字は**速度構成の平均**で、低速主体の bag では不当に小さく出る。")
            if hi_band is None:
                print("    ★高速帯の標本が無い＝**この bag では実効ゲインを判断できない**。")
                print("       SIM の較正値（0.515 / 0.25 s）を据え置き、速い走行の bag を待つこと。")
            else:
                print(f"    → 判断に使う値: **{hi_band:.3f}**（SIM の較正 0.515）。"
                      f"差が 15% 以上なら steer_realize_gain を実機用に差し替える")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
