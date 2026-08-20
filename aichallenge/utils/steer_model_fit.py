"""実現タイヤ角 / ワイヤ指令 の比を、速度帯・舵角帯で分けて出す（走行ゼロ）。
MPPI のロールアウトに入れるべき「舵の遅れ τ と実効ゲイン」を同定するのが目的。"""
import struct, sys
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
L = 1.087

def load(path):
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
    a = lambda z: np.array(z)
    ct, cs = a(ct), a(cs); o = np.argsort(ct); ct, cs = ct[o], cs[o]
    tt, tv, tw = a(tt), a(tv), a(tw); o = np.argsort(tt); tt, tv, tw = tt[o], tv[o], tw[o]
    return ct, cs, tt, tv, tw

def slope(x, y):
    return float(np.sum(x * y) / np.sum(x * x)) if np.sum(x * x) > 0 else float("nan")

for path in sys.argv[1:]:
    ct, cs, tt, tv, tw = load(path)
    print(f"\n=== {path.split('/')[-1]}  {tt[-1]-tt[0]:.0f}s ===")
    # 最良の遅れを 0.05 刻みで探す
    best = None
    for lag in np.arange(0.0, 0.61, 0.05):
        s = np.interp(tt - lag, ct, cs)
        ok = (tv > 3.0) & (np.abs(s) > 0.05)
        dr = np.arctan(tw[ok] * L / tv[ok])
        r2 = 1.0 - np.sum((dr - slope(s[ok], dr) * s[ok]) ** 2) / np.sum((dr - dr.mean()) ** 2)
        if best is None or r2 > best[1]:
            best = (float(lag), r2)
    lag, r2 = best
    s = np.interp(tt - lag, ct, cs)
    print(f"最良の遅れ τ={lag:.2f}s  R2={r2:.3f}")
    for lo, hi in [(1.0, 3.0), (3.0, 5.0), (5.0, 6.5), (6.5, 12.0)]:
        ok = (tv >= lo) & (tv < hi) & (np.abs(s) > 0.05)
        if ok.sum() < 100: print(f"  v {lo}-{hi}: n={ok.sum()} 標本不足"); continue
        dr = np.arctan(tw[ok] * L / tv[ok])
        print(f"  v {lo:4.1f}-{hi:4.1f} m/s  n={ok.sum():5d}  実現/指令 = {slope(s[ok], dr):.3f}"
              f"   ＝実効ゲイン {1/slope(s[ok], dr):.2f}")
    for lo, hi in [(0.05, 0.15), (0.15, 0.30), (0.30, 0.60), (0.60, 2.0)]:
        ok = (tv > 3.0) & (np.abs(s) >= lo) & (np.abs(s) < hi)
        if ok.sum() < 100: print(f"  |δ| {lo}-{hi}: n={ok.sum()} 標本不足"); continue
        dr = np.arctan(tw[ok] * L / tv[ok])
        print(f"  |δ指令| {lo:.2f}-{hi:.2f} rad  n={ok.sum():5d}  実現/指令 = {slope(s[ok], dr):.3f}")
