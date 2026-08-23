#!/usr/bin/env python3
"""A/B の判定を1枚にまとめる。**指標の優先順位を固定してから**結果を見る。

判定の順序（2026-08-23・結果を見る前に確定）
--------------------------------------------
  主指標   **v<4 秒/周**          複数チーム10走行で 秒/周 と r=+0.911（R²=0.83）
  副指標1  **crash 罰秒**         追突。総秒と r=+0.546。⚠️ **これが増えたら不採用**
  副指標2  **wall 罰秒**          総秒と r=+0.760
  参考     さっと率・追越成功・接触件数

⚠️ **接触件数を判定に使わない。** 複数チームで 壁接触 と 秒/周 は r=-0.293（符号すら逆）で、
   shibuya は壁接触18件・罰0秒で **52.4秒/周（全体2位）**。
   ＝ **罰にならない接触は無料**。罰になったものだけ数える。
⚠️ **総秒を主指標にしない。** クラウドでは罰速帯との相関が r=0.08-0.58 と弱く、停止に支配される。

使い方: python3 verdict.py <manifest>
"""
import argparse
import json
import math
import os
import re
import statistics as st

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def slow_and_pen(run, p, laps):
    d = f"{run}/d{p}"
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    T, V = [], []
    if os.path.exists(bag):
        with open(bag, "rb") as f:
            rd = make_reader(f, decoder_factories=[DecoderFactory()])
            dec = None
            for sch, ch, m in rd.iter_messages(topics=["/localization/kinematic_state"]):
                if dec is None:
                    dec = DecoderFactory().decoder_for("cdr", sch)
                o = dec(m.data)
                T.append(m.log_time * 1e-9)
                V.append(o.twist.twist.linear.x)
    if len(T) < 50 or laps < 1:
        return None
    T, V = np.array(T), np.array(V)
    dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
    return dt[V < 4.0].sum() / laps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    a = ap.parse_args()
    arms = {}
    for line in open(a.manifest):
        f = line.rstrip("\n").split("\t")
        if len(f) < 2:
            continue
        run, lbl = f[0], f[1]
        rd = f"output/{run}"
        try:
            summ = json.load(open(f"{rd}/result-summary.json"))
        except Exception:
            continue
        for p in (1, 2, 3):
            lg = f"{rd}/d{p}/autoware.log"
            if not os.path.exists(lg):
                continue
            t = open(lg, errors="ignore").read(3_000_000)
            if "mppi_controller" not in t:
                continue
            v = [x for x in summ["vehicles"] if x["vehicle_number"] == p]
            if not v:
                continue
            q = json.load(open(f"{rd}/d{p}-result-details.json"))
            bk = q.get("penalty_by_kind", {})
            laps = v[0]["lap_count"]
            s4 = slow_and_pen(rd, p, laps)
            if s4 is None:
                continue
            arms.setdefault(lbl, []).append({
                "run": run, "laps": laps, "total": v[0]["total_lap_time"],
                "v4": s4,
                "crash_s": bk.get("crash", {}).get("total_seconds", 0.0),
                "wall_s": bk.get("wall", {}).get("total_seconds", 0.0),
                "crash_n": bk.get("crash", {}).get("count", 0),
                "wall_n": bk.get("wall", {}).get("count", 0)})
    print(f"  {'腕':<6}{'n':>3}{'v<4 秒/周':>11}{'crash秒':>9}{'wall秒':>9}"
          f"{'総秒':>9}{'周':>4}")
    base = None
    for lbl in ("BASE", "FAST", "PROG", "SIDE"):
        if lbl not in arms:
            continue
        r = arms[lbl]
        m4 = st.mean(x["v4"] for x in r)
        cs = st.mean(x["crash_s"] for x in r)
        ws = st.mean(x["wall_s"] for x in r)
        tt = st.mean(x["total"] for x in r)
        lp = st.mean(x["laps"] for x in r)
        print(f"  {lbl:<6}{len(r):3d}{m4:11.1f}{cs:9.1f}{ws:9.1f}{tt:9.1f}{lp:4.1f}")
        if lbl == "BASE":
            base = (m4, cs, ws, tt)
        elif base:
            print(f"        {'':3}{m4-base[0]:+11.1f}{cs-base[1]:+9.1f}"
                  f"{ws-base[2]:+9.1f}{tt-base[3]:+9.1f}   ← BASE比")
    print("\n  判定: **主=v<4 秒/周が下がる** かつ **crash秒が増えない** なら採用。")
    print("  ⚠️ 接触件数は使わない（罰にならない接触は無料・r=-0.29）。")
    print("  ⚠️ n が小さいので、符号が揃わなければ「判定不能」と書く（差なしではない）。")


if __name__ == "__main__":
    main()
