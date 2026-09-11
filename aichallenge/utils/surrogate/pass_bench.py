"""サロゲートで「遅い相手を抜けるか」の事前絞り込み（09-11）。自車を参照線上 s に置き、8 m 前を v_r で走る合成相手。
出力: 抜けたか（自車 s が相手 s を 4 m 超えた）・所要秒・壁/相手の接触回数（サロゲートの台帳）。
"""
import sys, os, json, inspect, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import surrogate as S
ENV = str(S._PKG / "env" / "final_ver3") + "/"
l = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1); RS, RX, RY, RPSI = l[:, 0], l[:, 1], l[:, 2], l[:, 3]; TOT = float(RS[-1])
def at(s): s %= TOT; return float(np.interp(s, RS, RX)), float(np.interp(s, RS, RY)), float(np.interp(s, RS, RPSI))
def synth(path, s_ego, gap, v_r, dur=90.0, v0=3.0):
    t = np.arange(0.0, dur, 1 / 12.0)
    ex, ey, epsi = at(s_ego)
    rs = (s_ego + gap + v_r * t) % TOT
    rxy = np.column_stack([np.interp(rs, RS, RX), np.interp(rs, RS, RY)])[:, None, :]   # (N, M=1, 2)
    n = len(t)   # _ego_start が k±3 の標本を要求するので密な自車列を入れる（線上を v0 で進む見かけの軌跡）
    es = (s_ego + v0 * t) % TOT
    np.savez(path, ego_t=t, ego_x=np.interp(es, RS, RX), ego_y=np.interp(es, RS, RY),
             ego_yaw=np.interp(es, RS, RPSI), ego_v=np.full(n, v0),
             cmd_t=t, cmd_steer=np.zeros(n), cmd_v=np.full(n, v0), cmd_acc=np.zeros(n),
             riv_t=t, riv_xy=rxy, riv_ids=np.array(["d2"]), t0=0.0)
def run(s_ego, v_r, tset, mset, seed=0, gap=8.0, t_max=60.0):
    p = f"/tmp/pb_{s_ego}_{v_r}_{seed}.npz"; synth(p, s_ego, gap, v_r)
    out = S.race(p, t_max, tset, mset, seed, laps_goal=99, start_t=0.0)
    return out
if __name__ == "__main__" and "--sweep" not in sys.argv:
    print("race() の返り値:", type(S.race).__name__, "->", inspect.getsource(S.race).strip().splitlines()[-1].strip())
    r = run(92.0, 2.5, {}, {})
    print("型:", type(r), (list(r.keys())[:12] if isinstance(r, dict) else (len(r) if hasattr(r, "__len__") else r)))
    if isinstance(r, dict):
        for k, v in r.items(): print(f"  {k}: {type(v).__name__} {str(v)[:110]}")


def outcome(r, s_ego, gap, v_r):
    """抜けたか: 自車 s − 相手 s が +4 m を超えた最初の時刻。相手 s = s_ego+gap+v_r·t。"""
    for row in r["lat_hist"]:
        t, s = float(row[0]), float(row[1])
        rs = (s_ego + gap + v_r * t) % TOT
        d = (s - rs + TOT / 2) % TOT - TOT / 2
        if d > 4.0:
            return True, t
    return False, None


def sweep():
    ARMS = {"base": ({}, {}),
            "narrow": ({"pass_gate_need": 1.6, "pass_clearance": 1.5}, {"r_safe_lat": 1.5})}
    print(f"{'腕':7s} {'s':>4s} {'相手v':>5s} {'seed':>4s} {'抜けた':>5s} {'所要s':>6s} {'壁':>3s} {'接触':>4s} {'v<4秒':>6s}")
    agg = {}
    for arm, (tset, mset) in ARMS.items():
        for s_ego in (92.0, 180.0, 300.0):
            for v_r in (2.5, 6.0):
                for seed in (0, 1, 2):
                    r = run(s_ego, v_r, tset, mset, seed)
                    ok, tp = outcome(r, s_ego, 8.0, v_r)
                    L = r["ledger"]
                    agg.setdefault((arm, v_r), []).append((ok, tp, L["wall"], L["rival"]))
                    print(f"{arm:7s} {s_ego:4.0f} {v_r:5.1f} {seed:4d} {'○' if ok else '×':>5s} {tp if tp is not None else float('nan'):6.1f} {L['wall']:3d} {L['rival']:4d} {r['v_lt4_sec']:6.1f}")
    print("\n=== 集計（相手速度別）")
    for (arm, v_r), v in sorted(agg.items()):
        n = len(v); okn = sum(1 for x in v if x[0]); tps = [x[1] for x in v if x[1] is not None]
        print(f"  {arm:7s} 相手 {v_r:.1f} m/s: 抜けた {okn}/{n}  所要 中央 {np.median(tps) if tps else float('nan'):5.1f}s  壁/本 {np.mean([x[2] for x in v]):.2f}  接触/本 {np.mean([x[3] for x in v]):.2f}")


if __name__ == "__main__" and "--sweep" in sys.argv:
    sweep()
