#!/usr/bin/env python3
"""並走の窓に効く処置を、**窓の中の指標**で判定する。

なぜ（2026-08-24）
------------------
窓（lead 無し＆並走）は **17.4秒/戦 ＝ 1戦の約5%** しかない。ここだけに効く処置を
レース単位の v<4 秒/周（ペア差 sd=7.2）で判定すると、**2.84秒/周 の検出に50ペア＝19時間**
かかる。窓内 v<4（基準 2.84・sd 1.94）なら **約16ペア＝6時間**で決まる。
＝ **機構が動いたかは窓の中で見る。** 結果指標はそのあと。

⚠️ 窓の判定は自車ヨーへの射影による代用（戦術層は参照線の弧長投影）。
   両腕に同じ定義を当てるので腕間の比較には使えるが、絶対値を仕様の被覆率として読まないこと。

使い方: python3 aichallenge/utils/window_ab.py <manifest>
"""
import json, math, re, sys, statistics as st, random, itertools
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

LONG, LAT, LOOK, HALF = 3.0, 2.5, 20.0, 1.6


def one(run, p=1):
    d = f"output/{run}/d{p}"
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    T, V, X, Y, PSI, RT, RP = [], [], [], [], [], [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            o = dec[sch.name](m.data); t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                q = o.pose.pose.orientation
                T.append(t); V.append(o.twist.twist.linear.x)
                X.append(o.pose.pose.position.x); Y.append(o.pose.pose.position.y)
                PSI.append(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)))
            else:
                RT.append(t); RP.append([(v.position.x, v.position.y) for v in o.vehicles])
    T = np.array(T); V = np.array(V); RTa = np.array(RT)
    dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
    win = np.zeros(len(T), bool)
    for k in range(len(T)):
        j = int(np.argmin(np.abs(RTa - T[k])))
        if abs(RTa[j] - T[k]) > 0.5:
            continue
        c, s = math.cos(PSI[k]), math.sin(PSI[k])
        ov = lead = False
        for ox, oy in RP[j]:
            dx, dy = ox - X[k], oy - Y[k]
            ds, dl = c*dx + s*dy, -s*dx + c*dy
            if 0.0 < ds <= LOOK and abs(dl) <= HALF:
                lead = True
            if abs(ds) <= LONG and abs(dl) <= LAT:
                ov = True
        win[k] = ov and not lead
    summ = json.load(open(f"output/{run}/result-summary.json"))
    v = [x for x in summ["vehicles"] if x["vehicle_number"] == p][0]
    q = json.load(open(f"output/{run}/d{p}-result-details.json"))
    bk = q.get("penalty_by_kind", {})
    laps = max(v["lap_count"], 1)
    lg = open(f"{d}/autoware.log", errors="ignore").read()
    m = re.findall(r"並走回避 ([0-9.]+)秒\(余裕内([0-9.]+)秒/側反転(\d+)回\)", lg)
    slow = V < 4.0
    return dict(run=run, laps=laps, total=v["total_lap_time"],
                win_v4=float(dt[slow & win].sum()) / laps,
                win_sec=float(dt[win].sum()) / laps,
                v4=float(dt[slow].sum()) / laps,
                crash=bk.get("crash", {}).get("total_seconds", 0.0),
                wall=bk.get("wall", {}).get("total_seconds", 0.0),
                act=float(m[-1][0]) if m else 0.0,
                room=float(m[-1][1]) if m else 0.0,
                flip=int(m[-1][2]) if m else 0)


def main():
    rows = []
    for line in open(sys.argv[1]):
        f = line.rstrip("\n").split("\t")
        r = one(f[0]); r["lbl"] = f[1]
        rows.append(r)
        print(f"  {r['run']:<16}{r['lbl']:<6}窓内v<4 {r['win_v4']:5.2f}  窓 {r['win_sec']:5.2f}"
              f"  v<4 {r['v4']:6.2f}  crash {r['crash']:5.1f}  wall {r['wall']:5.1f}"
              f"  総秒 {r['total']:6.1f}  並走回避 {r['act']:5.1f}秒(余裕内{r['room']:4.1f}"
              f"/反転{r['flip']})", flush=True)
    arms = {}
    for r in rows:
        arms.setdefault(r["lbl"], []).append(r)
    print(f"\n  {'腕':<6}{'n':>3}{'窓内v<4':>9}{'窓秒/周':>9}{'v<4':>8}{'crash':>8}"
          f"{'wall':>8}{'総秒':>8}{'側反転':>8}")
    for lbl, e in arms.items():
        print(f"  {lbl:<6}{len(e):3d}{st.mean(x['win_v4'] for x in e):9.2f}"
              f"{st.mean(x['win_sec'] for x in e):9.2f}{st.mean(x['v4'] for x in e):8.2f}"
              f"{st.mean(x['crash'] for x in e):8.1f}{st.mean(x['wall'] for x in e):8.1f}"
              f"{st.mean(x['total'] for x in e):8.1f}{st.mean(x['flip'] for x in e):8.1f}")
    # ペア（連続2本が1ペア）
    keys = ["win_v4", "v4", "crash", "wall", "total"]
    print("\n  === ペア差（処置 − BASE・負が良い） ===")
    diffs = {k: [] for k in keys}
    for i in range(0, len(rows) - 1, 2):
        a, b = rows[i], rows[i + 1]
        on, off = (a, b) if a["lbl"] != "BASE" else (b, a)
        for k in keys:
            diffs[k].append(on[k] - off[k])
        print(f"  ペア{i//2+1}  窓内v<4 {on['win_v4']-off['win_v4']:+6.2f}   "
              f"v<4 {on['v4']-off['v4']:+6.2f}   crash {on['crash']-off['crash']:+6.1f}")
    print()
    for k in keys:
        d = diffs[k]
        if not d:
            continue
        random.seed(0)
        bs = sorted(st.mean(random.choices(d, k=len(d))) for _ in range(20000))
        obs = abs(st.mean(d)); cnt = 0
        for sg in itertools.product([1, -1], repeat=len(d)):
            if abs(st.mean([x*s for x, s in zip(d, sg)])) >= obs - 1e-12:
                cnt += 1
        print(f"  {k:<7} 平均 {st.mean(d):+7.2f}  中央 {st.median(d):+7.2f}"
              f"  95%CI [{bs[500]:+7.2f},{bs[19499]:+7.2f}]"
              f"  改善 {sum(1 for x in d if x < 0)}/{len(d)}"
              f"  ペア並べ替え p={cnt/2**len(d):.3f}")


main()
