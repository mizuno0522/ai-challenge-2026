"""MPPI のロールアウトが実車の軌跡を予測できるかを、実ログで開ループ検証する（走行ゼロ）。

手続き: 0.5秒ごとに実ログの状態 (x,y,psi) から出発し、**実ログの舵指令列**を食わせて
運動学自転車で前進させ、0.5/1.0/2.0秒先の予測位置を実測位置と比べる。
速度は実測プロファイルを与える（縦の誤差を除いて横のモデルだけを見るため）。

比べる3モデル:
  素     δ = wire                      ← ワイヤをそのままタイヤ角と見なす
  ゲイン δ = 0.515 * wire              ← 実測の静ゲインのみ
  較正   δ = 0.515 * wire(t-0.25s)     ← ゲイン + 遅れ（提案するロールアウト）
"""
import struct, sys, math
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
L = 1.087

def load(path):
    ct, cs, tt, tx, ty, tpsi, tv = [], [], [], [], [], [], []
    with open(path, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()]); dec = None
        for sch, ch, msg in rd.iter_messages(
                topics=["/control/command/control_cmd", "/localization/kinematic_state"]):
            t = msg.log_time * 1e-9
            if ch.topic.endswith("control_cmd"):
                ct.append(t); cs.append(struct.unpack_from("<f", msg.data, 20)[0])
            else:
                if dec is None: dec = DecoderFactory().decoder_for("cdr", sch)
                d = dec(msg.data); p = d.pose.pose.position; q = d.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                tt.append(t); tx.append(p.x); ty.append(p.y); tpsi.append(yaw)
                tv.append(d.twist.twist.linear.x)
    a = np.array
    ct, cs = a(ct), a(cs); o = np.argsort(ct); ct, cs = ct[o], cs[o]
    tt, tx, ty, tpsi, tv = map(a, (tt, tx, ty, tpsi, tv))
    o = np.argsort(tt)
    return ct, cs, tt[o], tx[o], ty[o], tpsi[o], tv[o]

def predict(t0, H, ct, cs, tt, tx, ty, tpsi, tv, gain, lag, dt=0.02):
    n = int(H / dt)
    x = np.interp(t0, tt, tx); y = np.interp(t0, tt, ty)
    psi = np.interp(t0, tt, np.unwrap(tpsi))
    for k in range(n):
        t = t0 + k * dt
        v = float(np.interp(t, tt, tv))
        delta = gain * float(np.interp(t - lag, ct, cs))
        psi += v * math.tan(delta) / L * dt
        x += v * math.cos(psi) * dt
        y += v * math.sin(psi) * dt
    return x, y, psi

for path in sys.argv[1:]:
    ct, cs, tt, tx, ty, tpsi, tv = load(path)
    psi_u = np.unwrap(tpsi)
    t0s = np.arange(tt[0] + 2.0, tt[-1] - 3.0, 0.5)
    print(f"\n=== {path.split('/')[-1]} 出発点 {len(t0s)}箇所 ===")
    print(f"{'モデル':<28}" + "".join(f"{h}s先の誤差(中央/p90)  " for h in (0.5, 1.0, 2.0)))
    for name, gain, lag in (("素 δ=wire", 1.0, 0.0),
                            ("ゲインのみ 0.515", 0.515, 0.0),
                            ("較正 0.515 + τ0.25", 0.515, 0.25)):
        row = f"{name:<28}"
        for H in (0.5, 1.0, 2.0):
            errs = []
            for t0 in t0s:
                if float(np.interp(t0, tt, tv)) < 3.0:   # 停止中は軌跡が出ないので除く
                    continue
                px, py, _ = predict(t0, H, ct, cs, tt, tx, ty, tpsi, tv, gain, lag)
                ax = np.interp(t0 + H, tt, tx); ay = np.interp(t0 + H, tt, ty)
                errs.append(math.hypot(px - ax, py - ay))
            e = np.array(errs)
            row += f"{np.median(e):6.2f} / {np.percentile(e,90):5.2f} m      "
        print(row)
