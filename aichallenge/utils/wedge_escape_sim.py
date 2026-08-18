#!/usr/bin/env python3
"""楔の姿勢から「後退の舵ごとの脱出可能性」を占有格子上で幾何評価する。

【なぜ作ったか・2026-08-18】
streak窓 A/B の反証で「変えるべきは後退の量でなく質（向き・側）」と分かった。
候補（側反転／舵を殺してまっすぐ下がる など）を**走らせる前に**、実際に詰まった
姿勢で幾何的に潰すための単体試験の枠。

⚠️ これは運動学（自転車モデル）と静的な占有格子だけの評価で、
   動力学・他車・罰速度は入っていない。**「幾何的に不可能」を潰す道具**であって、
   「幾何的に可能なら実車で成功する」は言えない（S字案の単体試験が
   壁geometryの誤りで否決された前例あり。格子は実測 0.85-1.00m の膨張帯を持つ）。

使い方:
    python3 wedge_escape_sim.py <x> <y> <yaw_rad>          # 1姿勢を評価
    python3 wedge_escape_sim.py --from-csv poses.csv       # x,y,yaw の列を一括評価
"""
import math
import sys
from pathlib import Path

ENV = Path(__file__).resolve().parents[1] / (
    "workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")

# 車体。measure_body_corners_not_center に従い4隅で判定する。
FRONT, REAR, HALF = 1.55, -0.51, 0.65
WHEELBASE = 1.087
DELTA_MAX = math.radians(32.0)

_grid = {}


def _load():
    if _grid:
        return
    txt = (ENV / "occupancy_grid_map.yaml").read_text()
    org = [float(v.split("- ")[1]) for v in txt.splitlines() if v.startswith("- ")][:2]
    res = float([v for v in txt.splitlines() if "resolution" in v][0].split(":")[1])
    with open(ENV / "occupancy_grid_map.pgm", "rb") as f:
        def tok():
            t = b""
            while True:
                c = f.read(1)
                if c in b" \t\r\n":
                    if t:
                        return t
                elif c == b"#":
                    while f.read(1) not in b"\r\n":
                        pass
                else:
                    t += c
        tok()
        w, h = int(tok()), int(tok())
        tok()
        data = f.read(w * h)
    _grid.update(dict(org=org, res=res, w=w, h=h, data=data))


def occupied(x, y):
    _load()
    g = _grid
    j = int((x - g["org"][0]) / g["res"])
    i = int((y - g["org"][1]) / g["res"])
    if not (0 <= j < g["w"] and 0 <= i < g["h"]):
        return True
    return (1.0 - g["data"][(g["h"] - 1 - i) * g["w"] + j] / 255.0) > 0.65


def body_free(x, y, yaw):
    """車体4隅＋辺の中点が free か。"""
    c, s = math.cos(yaw), math.sin(yaw)
    for lx in (FRONT, (FRONT + REAR) / 2, REAR):
        for ly in (-HALF, 0.0, HALF):
            if occupied(x + lx * c - ly * s, y + lx * s + ly * c):
                return False
    return True


def simulate_reverse(x, y, yaw, delta, dist, step=0.10):
    """舵 delta を固定して dist だけ後退（自転車モデル）。

    返り値: (実際に進めた弧長, 終端 yaw, 接触したか)
    接触した時点で止まる（AWSIM は接触しても後退は続くが、ここでは保守側）。
    """
    travelled = 0.0
    while travelled < dist:
        # 後退: 弧長 -step。ヨーの変化 = -step/ WB * tan(delta)
        yaw += (-step) / WHEELBASE * math.tan(delta)
        x += -step * math.cos(yaw)
        y += -step * math.sin(yaw)
        travelled += step
        if not body_free(x, y, yaw):
            return travelled, yaw, True
    return travelled, yaw, False


def evaluate(x, y, yaw, course_yaw=None):
    """この姿勢から、各舵での後退の到達距離とヨー回復を表にする。"""
    print(f"姿勢 ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)"
          f"  車体: {'free' if body_free(x, y, yaw) else '★既に接触域'}")
    rows = []
    for deg in (-32, -20, -10, 0, 10, 20, 32):
        d = math.radians(deg)
        tr, y2, hit = simulate_reverse(x, y, yaw, d, 5.0)
        dy = math.degrees(y2 - yaw)
        rec = ""
        if course_yaw is not None:
            e0 = abs(_wrap(yaw - course_yaw))
            e1 = abs(_wrap(y2 - course_yaw))
            rec = f"  ずれ角 {math.degrees(e0):5.1f}→{math.degrees(e1):5.1f}°"
        rows.append((deg, tr, hit))
        print(f"   舵 {deg:+3d}°: 後退 {tr:4.2f}m {'(接触で停止)' if hit else '(5m完走)  '}"
              f"  Δyaw {dy:+6.1f}°{rec}")
    best = max(rows, key=lambda r: r[1])
    print(f"   → 最長後退は 舵 {best[0]:+d}° の {best[1]:.2f}m")
    return rows


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def selftest():
    """参照線上の点は自由に後退できるはず。"""
    line = (ENV / "traj_mincurv_t48.csv").read_text().splitlines()[1:]
    ok = 0
    for ln in line[::35]:
        a = ln.split(",")
        x, y, psi = float(a[1]), float(a[2]), float(a[3])
        tr, _, hit = simulate_reverse(x, y, psi, 0.0, 3.0)
        if tr >= 2.9:
            ok += 1
    print(f"自己検査: 参照線上10点からの直進後退3.0m 成功 {ok}/10（10であるべき）")


if __name__ == "__main__":
    if len(sys.argv) == 1 or sys.argv[1] == "--selftest":
        selftest()
    elif sys.argv[1] == "--from-csv":
        for ln in open(sys.argv[2]).read().splitlines():
            if ln.startswith("#") or "," not in ln:
                continue
            a = [float(v) for v in ln.split(",")[:4]]
            evaluate(*a[:3], course_yaw=(a[3] if len(a) > 3 else None))
            print()
    else:
        evaluate(float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]),
                 course_yaw=float(sys.argv[4]) if len(sys.argv) > 4 else None)
