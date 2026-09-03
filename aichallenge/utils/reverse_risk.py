#!/usr/bin/env python3
"""後退中に後方へ相手が居た曝露量（新ルール §41・2026-09-03）。

    python3 aichallenge/utils/reverse_risk.py <manifest|run> [...]

【なぜ要るか】事務局の 9/3 アナウンスで **「後退して接触した車両(reverse)にも
CRASH(P1) ペナルティが発動する」** ようになった。我々の脱出は後退を使うが、
`stuck_recovery._blocked_by_rival` は `0.0 < lon` ＝**前方しか見ていない**。
後方確認はコードのどこにも無い。よって「今の版で後退中に後方 R m 以内へ相手が
居た秒数」がそのまま**新しい失点の上界**になる。

出すもの:
    後退秒 / 後退の回数 / 後退中に後方 3m 以内に相手が居た秒数（=危険秒）/ 最接近

⚠️ gear_cmd は ros2idl で mcap_ros2 が復号できない（[[cache_cmd]] と同じ）ので手で CDR を解く。
   GearCommand = builtin_interfaces/Time stamp(int32 sec + uint32 nanosec) + uint8 command。
⚠️ 相手位置は /v2x/vehicle_positions（自車も入っているので 0.5m 以内は自車として除く）。
"""
import glob, os, struct, sys, math
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ROOT = "/home/mizuno/aichallenge-racingkart"
REVERSE = 20          # autoware_auto_vehicle_msgs/GearCommand.REVERSE
REAR_R = 3.0          # 後方の観測半径 [m]（車長 1.6 + 余裕）
CONTACT_R = 1.85      # 接触が起きる中心間距離（実測・[[abeam_stall_is_contact_penalty]]）


def read_bag(bagdir):
    b = sorted(glob.glob(os.path.join(bagdir, "**", "*.mcap"), recursive=True))
    if not b:
        return None
    gear, v2x, odom = [], [], []
    for f in b:
        r = make_reader(open(f, "rb"), decoder_factories=[DecoderFactory()])
        for sch, ch, msg in r.iter_messages(
                topics=["/control/command/gear_cmd"]):
            d = msg.data
            # 4B CDR header + 8B stamp -> command
            gear.append((msg.log_time / 1e9, d[12]))
        r = make_reader(open(f, "rb"), decoder_factories=[DecoderFactory()])
        for sch, ch, m, ro in r.iter_decoded_messages(
                topics=["/v2x/vehicle_positions",
                        "/localization/kinematic_state"]):
            t = m.log_time / 1e9
            if ch.topic.endswith("vehicle_positions"):
                hs = ro.header.stamp
                v2x.append((t, hs.sec + hs.nanosec * 1e-9,
                            [(v.vehicle_id, v.position.x, v.position.y)
                             for v in ro.vehicles]))
            else:
                p = ro.pose.pose.position
                q = ro.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y ** 2 + q.z ** 2))
                odom.append((t, p.x, p.y, yaw))
    return gear, v2x, odom


def analyse(bagdir):
    got = read_bag(bagdir)
    if not got:
        return None
    gear, v2x, odom = got
    if not gear or not odom:
        return None
    gear.sort(); v2x.sort(); odom.sort()
    gt = np.array([g[0] for g in gear]); gc = np.array([g[1] for g in gear])
    ot = np.array([o[0] for o in odom])
    ox = np.array([o[1] for o in odom]); oy = np.array([o[2] for o in odom])
    oyaw = np.array([o[3] for o in odom])
    lag = [t - hs for t, hs, _ in v2x if hs > 1.0]

    vt = np.array([v[0] for v in v2x]) if v2x else np.zeros(0)
    rev_sec = danger_sec = 0.0
    nearest = 9e9
    bouts = 0
    hits = 0            # ★接触距離を割った後退の回数 ＝ 新ルールで増える CRASH の件数
    bout_hit = False
    prev = False
    for i in range(len(gt) - 1):
        dt = min(gt[i + 1] - gt[i], 0.2)
        is_rev = gc[i] == REVERSE
        if is_rev and not prev:
            bouts += 1
            bout_hit = False
        prev = is_rev
        if not is_rev:
            continue
        rev_sec += dt
        if not v2x:
            continue
        k = int(np.searchsorted(ot, gt[i])); k = min(max(k, 0), len(ot) - 1)
        j = int(min(np.searchsorted(vt, gt[i]), len(v2x) - 1))
        c, s_ = math.cos(oyaw[k]), math.sin(oyaw[k])
        for vid, rx, ry in v2x[j][2]:
            dx, dy = rx - ox[k], ry - oy[k]
            if math.hypot(dx, dy) < 0.5:      # 自車
                continue
            lon = c * dx + s_ * dy
            lat = -s_ * dx + c * dy
            if lon < 0.0 and math.hypot(lon, lat) <= REAR_R:
                d = math.hypot(lon, lat)
                danger_sec += dt
                nearest = min(nearest, d)
                # ★中心間が接触距離を割った＝新ルールなら CRASH が 1 件付く。
                #    1 回の後退につき 1 件だけ数える（連鎖で膨らませない・
                #    [[three_cars_clean_four_cars_break]] の教訓）。
                if d <= CONTACT_R and not bout_hit:
                    bout_hit = True
                    hits += 1
                break
    return dict(rev=rev_sec, bouts=bouts, danger=danger_sec,
                hits=hits, near=nearest, lag=lag)


def main(args):
    runs = []          # [(run, {slot: arm})]
    for a in args:
        if a.endswith(".manifest"):
            for ln in open(a):
                p = ln.rstrip("\n").split("\t")
                if len(p) < 6:
                    continue
                hz = [float(v) for v in p[6].replace("hz=", "").split()
                      if v not in ("?", "")] if len(p) > 6 else []
                if hz and min(hz) < 29.0:
                    continue
                runs.append((p[1], {int(c.split("=")[0][1]): c.split("=")[1]
                                    for c in p[2:6]}))
        else:
            runs.append((a, {}))
    tot = dict(rev=0.0, bouts=0, danger=0.0, hits=0, near=9e9)
    lags, ncar = [], 0
    print(f"{'run':18}{'slot':>5}{'後退秒':>8}{'回数':>6}{'危険秒':>8}{'★接触件':>9}{'最接近':>8}")
    per_arm = {}
    for run, slots in runs:
        for slot in (1, 2, 3, 4):
            d = os.path.join(ROOT, "output", run, f"d{slot}")
            if not os.path.isdir(d):
                continue
            r = analyse(d)
            if not r:
                continue
            ncar += 1
            lags += r["lag"]
            for k in ("rev", "bouts", "danger", "hits"):
                tot[k] += r[k]
            tot["near"] = min(tot["near"], r["near"])
            arm = slots.get(slot)
            if arm:
                a = per_arm.setdefault(arm, dict(n=0, rev=0.0, bouts=0,
                                                 danger=0.0, hits=0, near=9e9))
                a["n"] += 1
                for k in ("rev", "bouts", "danger", "hits"):
                    a[k] += r[k]
                a["near"] = min(a["near"], r["near"])
            if r["rev"] > 0.05:
                print(f"{run:18}{'d'+str(slot):>5}{r['rev']:8.1f}{r['bouts']:6d}"
                      f"{r['danger']:8.1f}{r['hits']:9d}"
                      f"{(r['near'] if r['near']<9e8 else float('nan')):8.2f}")
    print(f"\n== {ncar} 台ぶん")
    print(f"  後退 合計 {tot['rev']:.1f}s / {tot['bouts']} 回"
          f"  = {tot['rev']/max(ncar,1):.2f}s・{tot['bouts']/max(ncar,1):.2f}回 /台")
    print(f"  ★後方 {REAR_R}m 以内に相手が居た後退秒 {tot['danger']:.1f}s"
          f"  = {tot['danger']/max(ncar,1):.2f}s/台"
          f"  （後退秒の {100*tot['danger']/max(tot['rev'],1e-9):.0f}%）")
    print(f"  ★接触距離({CONTACT_R}m)を割った後退 {tot['hits']} 回"
          f"  = {tot['hits']/max(ncar,1):.3f} 件/台 = {4*tot['hits']/max(ncar,1):.2f} 件/レース")
    print(f"     ＝ 新ルールで増える CRASH の件数の見積り。"
          f"SIM 決勝の順位は**罰の生件数**で付くので、これが決め手。")
    print(f"  最接近 {tot['near'] if tot['near']<9e8 else float('nan'):.2f} m")
    if per_arm:
        print("\n★腕別 — 判定順は ①接触件 → ②後退が減っていないこと（臆病化の検査）")
        print(f"  {'腕':8}{'n':>4}{'①接触件/台':>12}{'②後退秒/台':>12}"
              f"{'②後退回/台':>12}{'危険秒/台':>11}{'最接近':>8}")
        for a_ in sorted(per_arm):
            v = per_arm[a_]
            n = max(v["n"], 1)
            print(f"  {a_:8}{v['n']:4d}{v['hits']/n:12.3f}{v['rev']/n:12.2f}"
                  f"{v['bouts']/n:12.2f}{v['danger']/n:11.2f}"
                  f"{(v['near'] if v['near']<9e8 else float('nan')):8.2f}")
        print("  ⚠️ ②が下がっていたら**不採用**。「後退を減らして危険を消した」のは治療ではない。")
        print("     雑音床は同一設定の腕どうし（BASE 対 BASE2 / REAR 対 REAR2）の差で読む。")

    if lags:
        print("\n  ⚠️ V2X の遅延はここでは出さない。bag の log_time（実時刻）と"
              "header.stamp（ROS 時刻）は**別の時計**で、引き算できない。"
              "\n     正しい計器は `aichallenge/utils/v2x_lag.py`（/clock で揃えてから引く）。")


if __name__ == "__main__":
    main(sys.argv[1:] or [f"{ROOT}/output/duel4_regression.manifest"])
