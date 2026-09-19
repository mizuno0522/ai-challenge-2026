"""§6.8 雨プロファイルの煙試験の判定（清走 1 台・2026-09-19）。走らせる前に書いた。
合格線（腕ごと・全本）: ①6 周完走 ②罰 0（crash/wall/over）③脱出 0 ④[mppi] Ave の最小 >= 29.5 Hz
⑤2-6 周目のラップの幅 < 2.0 s（発振・床張り付きの代理）。7 分の算術用に 420 s 時点の推定周回も出す。
使い方: python3 aichallenge/utils/rain_smoke_report.py output/rain_smoke_0919.manifest
"""
import json, os, re, sys
ESC = re.compile(r"Escape started"); HZ = re.compile(r"\[mppi\] Ave: *([\d.]+)")
EGO = re.compile(r"🏁ego .* v=([-+\d.]+) ")
# 蛇行の指標（Q4）: 予測誤差の横 p90（累積の最終行）・|cte| の平均と p90・計画の壁余裕 p10 の最小・舵の符号反転（2 Hz の 🏁ego 行）
PERR = re.compile(r"MPPI運転中 n= *\d+ 総([\d.]+) \[縦([\d.]+)/横([\d.]+)\] 横p90 ([\d.]+)m")
CTE = re.compile(r" cte=([-+\d.]+) head="); WALL = re.compile(r"計画の余裕min 中央([-+\d.]+)m p10 ([-+\d.]+)m")
STEER = re.compile(r"🏁ego .*舵=([-+\d.]+) "); WCTE = re.compile(r"\[mppi\] w_cte -> ([\d.]+)")


def one(run):
    d = f"output/{run}"; s = f"{d}/result-summary.json"
    if not os.path.exists(s): return {"run": run, "ok": False, "why": "result-summary 無し（時間切れ/未完）"}
    v = json.load(open(s))["vehicles"][0]
    laps = v.get("laps", []); tot = v.get("total_lap_time", 0.0)
    log = ""
    for c in ("d1", "d0"):
        p = f"{d}/{c}/autoware.log"
        if os.path.exists(p): log = open(p, errors="ignore").read(); break
    pen = {"count": -1}
    for c in ("d1", "d0"):
        p = f"{d}/{c}-result-details.json"
        if os.path.exists(p):
            det = json.load(open(p))
            pen = {"count": det.get("penalty_count", 0),
                   "kinds": {k: x["count"] for k, x in det.get("penalty_by_kind", {}).items() if x["count"]}}
            break
    hz = [float(x) for x in HZ.findall(log)]; vs = [float(x) for x in EGO.findall(log)]
    spread = (max(laps[1:]) - min(laps[1:])) if len(laps) > 2 else float("nan")
    # 420 s（実機 7 分）時点の周回の推定
    acc, n420 = 0.0, 0.0
    for L in laps:
        if acc + L <= 420: acc += L; n420 += 1
        else: n420 += (420 - acc) / L; break
    r = {"run": run, "laps": len(laps), "finished": v.get("finished"), "total": round(tot, 1),
         "lap_med": round(sorted(laps)[len(laps) // 2], 2) if laps else None, "spread": round(spread, 2),
         "laps@420s": round(n420, 2), "esc": len(ESC.findall(log)), "hz_min": min(hz) if hz else None,
         "v_mean": round(sum(vs) / len(vs), 2) if vs else None,
         "v<2.6_share": round(sum(1 for x in vs if x < 2.6) / len(vs), 3) if vs else None, "pen": pen}
    pe = PERR.findall(log); ct = sorted(abs(float(x)) for x in CTE.findall(log)); wl = WALL.findall(log)
    st = [float(x) for x in STEER.findall(log)]
    flips = sum(1 for a, b in zip(st, st[1:]) if a * b < 0 and abs(a - b) > 0.1)
    r.update({"pred_lat_p90": float(pe[-1][3]) if pe else None,
              "cte_mean": round(sum(ct) / len(ct), 3) if ct else None,
              "cte_p90": ct[int(len(ct) * 0.9)] if ct else None,
              "wall_p10_min": min(float(b) for _, b in wl) if wl else None,
              "steer_flips/lap": round(flips / max(len(laps), 1), 1), "w_cte_set": WCTE.findall(log)[-1:] })
    r["ok"] = bool(r["finished"] and r["laps"] >= 6 and r["esc"] == 0 and pen["count"] == 0 and (r["hz_min"] or 0) >= 29.5
                   and r["spread"] < 2.0)
    return r


for line in open(sys.argv[1]):
    arm, run = line.split()
    print(arm, json.dumps(one(run), ensure_ascii=False))
