#!/usr/bin/env python3
"""gate3 の 1 本を bag から判定する（AWSIM の json だけに頼らない）。

    python3 aichallenge/utils/gate3_check.py output/gate3/<run>

⚠️ `safety-gate-result.json` の mtime は **AWSIM の起動時にも動く**ので完了マーカーに使えない
（09-02 に一度これで待ちを誤った）。合否は「軌跡が成功の箱に入ったか」で自分でも見る。
"""
import glob, json, math, os, sys
import numpy as np

BOX = [(89651.05, 43118.86), (89649.75, 43116.57),
       (89656.03, 43115.42), (89654.75, 43117.60)]
START = (89665.83, 43124.01)


def traj_of(d):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    out = []
    for f in sorted(glob.glob(os.path.join(d, "**", "*.mcap"), recursive=True)):
        with open(f, "rb") as fh:
            r = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, _, raw, m in r.iter_decoded_messages(
                    topics=["/localization/kinematic_state"]):
                p = m.pose.pose.position
                out.append((raw.log_time / 1e9, p.x, p.y, m.twist.twist.linear.x))
    return np.array(out) if out else None


def main(d):
    j = {}
    rp = os.path.join(d, "result.json")
    if os.path.exists(rp):
        try:
            j = json.load(open(rp))["tests"][0]
        except Exception:
            pass
    tr = traj_of(d)
    print(f"== {os.path.basename(d)}")
    print(f"  AWSIM: passed={j.get('passed','?')}  {j.get('fail_reason','')}")
    if tr is None:
        print("  ⚠️ bag が無い"); return
    from matplotlib.path import Path
    b = np.array(BOX); c = b.mean(0)
    b = b[np.argsort(np.arctan2(b[:, 1] - c[1], b[:, 0] - c[0]))]
    inb = Path(b).contains_points(tr[:, 1:3])
    t0 = tr[0, 0]
    dist = float(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])).sum())
    dmin = float(np.min(np.hypot(tr[:, 1] - c[0], tr[:, 2] - c[1])))
    print(f"  軌跡 {len(tr)} 点 {tr[-1,0]-t0:.0f}s  移動 {dist:.1f} m  最大|v| {np.abs(tr[:,3]).max():.2f}")
    print(f"  開始 ({tr[0,1]:.2f},{tr[0,2]:.2f})  Y 最小 {tr[:,2].min():.2f}（箱は Y 43115.4-43118.9）")
    print(f"  箱の中心までの最接近 {dmin:.2f} m")
    if inb.any():
        i = int(np.argmax(inb))
        print(f"  ✅ 箱に入った: t+{tr[i,0]-t0:.1f}s ({tr[i,1]:.2f},{tr[i,2]:.2f}) 速度 {tr[i,3]:.2f}  滞在 {inb.sum()} 点")
    else:
        print("  ❌ 箱に入っていない")
    # 止まった所（最後に 0.3 m/s を超えていた地点）
    mv = np.abs(tr[:, 3]) > 0.3
    if mv.any():
        k = int(np.flatnonzero(mv)[-1])
        print(f"  最後に動いていた地点 t+{tr[k,0]-t0:.1f}s ({tr[k,1]:.2f},{tr[k,2]:.2f})")


if __name__ == "__main__":
    main(sys.argv[1])
