"""§6.8 止まった車が複数いる土俵の判定（2026-09-19 夜）。走らせる前に書いた。
問い: 止まった車を避ける切り返しで、自車（d1）の横加速度が雨の想定（W2 4.0 / W1 5.0 m/s^2）をどれだけ超えるか。
      値を下げると（DRY→W1→W2）ピークが下がるか。罰・脱出は増えないか。
計器: 🏁ego 行（2 Hz）の yaw と v から a_lat = v * |Δyaw| / Δt。⚠️ 2 Hz なので鋭いピークは鈍る＝**下限**として読む。
      清走の同じ腕（rain_smoke_0919*.manifest）を対照にして「交通で増えた分」を出す。
見るもの（腕ごと）: a_lat p50/p95/p99/max・4.0/5.0/6.0 超の秒数・|舵| p95・罰（種別）・脱出・周回・Hz・d3 が本当に止まったか。
事前の予測: DRY は回避で a_lat が 6 を大きく超える／W1・W2 は v_max が低いぶん下がるが ay_max（5.0/4.0）は超える瞬間が残る。
使い方: python3 aichallenge/utils/rain_stalled_report.py output/rain_verify_stalled.manifest [清走の manifest ...]
"""
import json, math, os, re, sys
EGO = re.compile(r"\[(\d+\.\d+)\].*🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=([-+\d.]+) v=([-+\d.]+) 指令 舵=([-+\d.]+)")
ESC = re.compile(r"Escape started"); HZ = re.compile(r"\[mppi\] Ave: *([\d.]+)")


def pct(a, q):
    a = sorted(a)
    return a[min(len(a) - 1, int(len(a) * q))] if a else float("nan")


def alat(log):
    rows = [(float(t), float(x), float(y), float(yaw), float(v), float(st)) for t, x, y, yaw, v, st in EGO.findall(log)]
    out, steer = [], []
    for (t0, _, _, y0, v0, _), (t1, _, _, y1, v1, s1) in zip(rows, rows[1:]):
        dt = t1 - t0
        if not 0.2 < dt < 1.5: continue
        dy = (y1 - y0 + math.pi) % (2 * math.pi) - math.pi
        out.append((0.5 * (v0 + v1) * abs(dy) / dt, dt)); steer.append(abs(s1))
    return out, steer, rows


def one(run, car="d1"):
    d = f"output/{run}"; lp = f"{d}/{car}/autoware.log"
    if not os.path.exists(lp): return {"run": run, "why": "log 無し"}
    log = open(lp, errors="ignore").read()
    a, steer, rows = alat(log)
    vals = [x for x, _ in a]
    r = {"run": run, "n": len(vals),
         "alat_p50": round(pct(vals, .5), 2), "alat_p95": round(pct(vals, .95), 2),
         "alat_p99": round(pct(vals, .99), 2), "alat_max": round(max(vals), 2) if vals else None,
         "sec>4": round(sum(dt for x, dt in a if x > 4.0), 1), "sec>5": round(sum(dt for x, dt in a if x > 5.0), 1),
         "sec>6": round(sum(dt for x, dt in a if x > 6.0), 1), "steer_p95": round(pct(steer, .95), 3),
         "esc": len(ESC.findall(log)), "hz_min": min([float(x) for x in HZ.findall(log)] or [0])}
    det = f"{d}/{car}-result-details.json"
    if os.path.exists(det):
        j = json.load(open(det))
        r.update({"laps": j.get("lap_count"), "total": round(j.get("total_lap_time", 0.0), 1),
                  "pen": {k: v["count"] for k, v in j.get("penalty_by_kind", {}).items() if v["count"]}})
    # d3（落とした車）と d4（動かない車）が本当に止まっていたか: AWSIM の結果の周回数
    for c in ("d3", "d4"):
        p = f"{d}/{c}-result-details.json"
        if os.path.exists(p): r[f"{c}_laps"] = json.load(open(p)).get("lap_count")
    return r


for mf in sys.argv[1:]:
    print("==", mf)
    for line in open(mf):
        arm, run = line.split()
        print(arm, json.dumps(one(run.split("/")[0]), ensure_ascii=False))
