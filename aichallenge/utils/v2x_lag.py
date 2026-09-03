#!/usr/bin/env python3
"""V2X の観測時刻がどれだけ古いか（N3 の陽性対照・2026-09-03）。

    python3 aichallenge/utils/v2x_lag.py <run|manifest> [...]

【なぜ要るか】運営が V2X に **100-200 ms の伝送遅延**を入れた（§0.4c-3）。
我々の処置は「`header.stamp` を使って dt を取り、遅延ぶん外挿する」なので、
**stamp が本当に観測時刻を持っているか**が処置の前提。持っていなければ処置を捨てる。

⚠️ **時計を揃えること。** 最初に書いた版は bag の `log_time`（記録した実時刻・epoch）から
   `header.stamp`（ROS 時刻）を引いて「遅延 1.788e12 ms」という無意味な値を出した。
   ROS 側の「今」は `/clock`（sim 時刻）なので、**log_time → sim 時刻に直してから引く**。

出すもの:
    lag = sim時刻(そのメッセージを記録した瞬間) − header.stamp
    旧 AWSIM ではほぼ 0（＋1 tick ぶん）、更新版では 100-200 ms が出るはず。
"""
import glob, os, sys
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ROOT = "/home/mizuno/aichallenge-racingkart"


def one(bagdir):
    files = sorted(glob.glob(os.path.join(bagdir, "**", "*.mcap"), recursive=True))
    if not files:
        return None
    clk_lt, clk_st, lags, arr_only = [], [], [], 0
    for f in files:
        r = make_reader(open(f, "rb"), decoder_factories=[DecoderFactory()])
        for sch, ch, m, ro in r.iter_decoded_messages(
                topics=["/clock", "/v2x/vehicle_positions"]):
            if ch.topic == "/clock":
                clk_lt.append(m.log_time / 1e9)
                clk_st.append(ro.clock.sec + ro.clock.nanosec * 1e-9)
            else:
                per = [getattr(v, "header", None) for v in ro.vehicles]
                st = None
                for h in per:
                    if h is not None:
                        t = h.stamp.sec + h.stamp.nanosec * 1e-9
                        if t > 1e-9:
                            st = t
                            break
                if st is None:
                    t = ro.header.stamp.sec + ro.header.stamp.nanosec * 1e-9
                    if t > 1e-9:
                        st = t
                        arr_only += 1
                if st is not None:
                    lags.append((m.log_time / 1e9, st))
    if not clk_lt or not lags:
        return None
    clk_lt = np.array(clk_lt); clk_st = np.array(clk_st)
    o = np.argsort(clk_lt); clk_lt, clk_st = clk_lt[o], clk_st[o]
    lt = np.array([a for a, _ in lags]); st = np.array([b for _, b in lags])
    sim_now = np.interp(lt, clk_lt, clk_st)
    return sim_now - st, arr_only, len(lags)


def main(args):
    runs = []
    for a in args:
        if a.endswith(".manifest"):
            runs += [l.split("\t")[1] for l in open(a) if len(l.split("\t")) >= 6]
        else:
            runs.append(a)
    all_lag, arr_only, n = [], 0, 0
    for run in runs:
        for s in (1, 2, 3, 4):
            d = os.path.join(ROOT, "output", run, f"d{s}")
            if not os.path.isdir(d):
                continue
            got = one(d)
            if got is None:
                continue
            lg, ao, nn = got
            all_lag.append(lg); arr_only += ao; n += nn
    if not all_lag:
        print("⚠️ /clock か header.stamp が無い＝この bag では測れない"); return
    L = np.concatenate(all_lag) * 1e3
    print(f"== V2X の観測遅延  n={n:,}  （配列 header に頼った件 {arr_only:,}）")
    for q in (5, 50, 90, 99):
        print(f"   p{q:<3d} {np.percentile(L, q):8.1f} ms")
    print(f"   平均 {L.mean():8.1f} ms   最大 {L.max():8.1f} ms")
    print()
    med = np.percentile(L, 50)
    # 判定線の根拠: V2X は 30-40Hz で出るので、遅延ゼロでも「1 サンプルぶん古い」
    # 25-35ms は必ず乗る。よって **60ms 未満は「伝送遅延なし」**（旧 AWSIM）。
    if med < 60.0:
        print(f"   → 中央 {med:.0f}ms ＝ 発行間隔ぶんの古さだけ＝**伝送遅延なし**（旧 AWSIM）。")
        print("     stamp は実時計を持っており使える。更新版で +100-200ms 乗れば陽性対照は成立。")
    elif med < 400.0:
        print(f"   → 中央 {med:.0f}ms ＝ **伝送遅延が乗っている**。stamp で補償できる＝N3 は有効。")
    else:
        print("   → 想定外に大きい。stamp の意味が違う可能性＝**N3 の処置は捨てる**。")


if __name__ == "__main__":
    main(sys.argv[1:] or [f"{ROOT}/output/duel4_regression.manifest"])
