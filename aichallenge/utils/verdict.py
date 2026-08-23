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

RV = {}
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def slow_and_pen(run, p, laps, near_m=15.0):
    """(v<4, 停止, 0.5-2, 2-4, **曝露秒**) を返す。

    ⚠️ **曝露で正規化する**（2026-08-23 利用者の指摘）:
    「速くなって追い越し機会が増えると、**同じ確率でも罰の件数は増える**方向になる。
      正しい判断をするには総秒も含めた割合でも見たほうがいい。」
    ＝ 攻める変更は**分母（機会）を増やす**ので、件数だけ見ると必ず不利に出る。
       罰は **曝露あたり**で比べる。曝露＝相手が近く(15m)に居た時間。
    memory: dilution_kills_the_ab（処置が発火の24%にしか触らず必要本数が22→469本になった）
    """
    d = f"{run}/d{p}"
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    T, V, R = [], [], []
    if os.path.exists(bag):
        with open(bag, "rb") as f:
            rd = make_reader(f, decoder_factories=[DecoderFactory()])
            dec = {}
            for sch, ch, m in rd.iter_messages(
                    topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
                if sch.name not in dec:
                    dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
                o = dec[sch.name](m.data)
                if ch.topic.endswith("kinematic_state"):
                    T.append(m.log_time * 1e-9)
                    V.append(o.twist.twist.linear.x)
                    P = o.pose.pose.position
                    R.append((P.x, P.y))
                else:
                    RV.setdefault(run + str(p), []).append(
                        (m.log_time * 1e-9,
                         [(v.position.x, v.position.y) for v in o.vehicles]))
    if len(T) < 50 or laps < 1:
        return None
    T, V = np.array(T), np.array(V)
    dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
    # 曝露: 相手が near_m 以内に居た時間
    riv = RV.get(run + str(p), [])
    expo = 0.0
    if riv:
        rt = np.array([x[0] for x in riv])
        for k in range(len(T)):
            j = int(np.argmin(np.abs(rt - T[k])))
            if abs(rt[j] - T[k]) > 0.5 or not riv[j][1]:
                continue
            ex, ey = R[k]
            if min(math.hypot(ox - ex, oy - ey) for ox, oy in riv[j][1]) <= near_m:
                expo += dt[k]
    return (expo,
            dt[V < 4.0].sum() / laps,
            dt[V < 0.5].sum() / laps,
            dt[(V >= 0.5) & (V < 2.0)].sum() / laps,
            dt[(V >= 2.0) & (V < 4.0)].sum() / laps)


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
            got = slow_and_pen(rd, p, laps)
            if got is None:
                continue
            expo, s4, b0, b1, b2 = got
            arms.setdefault(lbl, []).append({
                "run": run, "laps": laps, "total": v[0]["total_lap_time"],
                "v4": s4, "b_stop": b0, "b_low": b1, "b_mid": b2, "expo": expo,
                "crash_s": bk.get("crash", {}).get("total_seconds", 0.0),
                "wall_s": bk.get("wall", {}).get("total_seconds", 0.0),
                "crash_n": bk.get("crash", {}).get("count", 0),
                "wall_n": bk.get("wall", {}).get("count", 0)})
    # ⚠️ 帯別に分解する（ピアの指摘）。上位との差は「止まる」より「中途半端に遅い」に出る:
    #     shibuya  停止1.0 / 0.5-2 0.6 / **2-4 0.3**
    #     我々最良  停止1.5 / 0.5-2 1.5 / **2-4 3.0**
    print(f"  {'腕':<6}{'n':>3}{'v<4':>7}{'停止':>7}{'0.5-2':>7}{'2-4':>7}"
          f"{'曝露秒':>8}{'crash秒':>9}{'crash/曝露':>11}{'wall秒':>8}{'総秒':>8}")
    base = None
    # ⚠️ 腕名を決め打ちしない（K28 が表示されず気付いた）。BASE を先頭に、残りは出現順。
    order = ["BASE"] + [k for k in arms if k != "BASE"]
    for lbl in order:
        if lbl not in arms:
            continue
        r = arms[lbl]
        m4 = st.mean(x["v4"] for x in r)
        cs = st.mean(x["crash_s"] for x in r)
        ws = st.mean(x["wall_s"] for x in r)
        tt = st.mean(x["total"] for x in r)
        lp = st.mean(x["laps"] for x in r)
        q0 = st.mean(x["b_stop"] for x in r)
        q1 = st.mean(x["b_low"] for x in r)
        q2 = st.mean(x["b_mid"] for x in r)
        ex = st.mean(x["expo"] for x in r)
        # ⚠️ **率で見る**（利用者の指摘）: 速くなれば機会が増え、同じ確率でも件数は増える
        rate = 1000.0 * cs / ex if ex > 0 else 0.0
        print(f"  {lbl:<6}{len(r):3d}{m4:7.1f}{q0:7.1f}{q1:7.1f}{q2:7.1f}"
              f"{ex:8.0f}{cs:9.1f}{rate:11.1f}{ws:8.1f}{tt:8.1f}")
        if lbl == "BASE":
            base = (m4, cs, ws, tt, q0, q1, q2, rate, ex)
        elif base:
            print(f"        {'':3}{m4-base[0]:+7.1f}{q0-base[4]:+7.1f}{q1-base[5]:+7.1f}"
                  f"{q2-base[6]:+7.1f}{ex-base[8]:+8.0f}{cs-base[1]:+9.1f}"
                  f"{rate-base[7]:+11.1f}{ws-base[2]:+8.1f}{tt-base[3]:+8.1f}  ←BASE比")
    print("\n  === 判定（**結果を見る前に固定・2026-08-23**） ===")
    print("  採用の条件: **v<4 秒/周が下がる** かつ **crash/曝露（率）が悪化しない**")
    print("  ⚠️ **件数でなく率で見る**（利用者の指摘・2026-08-23）:")
    print("     速くなると追い越し機会（曝露）が増えるので、**同じ確率でも件数は増える**。")
    print("     攻める変更は分母を増やすため、件数だけで判定すると必ず不利に出る。")
    print("     率が同じで件数だけ増えたなら、それは**機会が増えただけ**＝採用してよい。")
    print("  補助: 率が読めないほど n が小さいときは crash罰秒 +10秒/戦 までを許容")
    print("  ⚠️ 「増えたらゼロ許容」にしない。crash罰は1件およそ10秒なので、")
    print("     BASE が 0 のとき『1件でも出たら不採用』になってしまう（ピアの指摘）。")
    print("     n が小さいうちは **1件ぶん(+10秒/戦)** までを誤差として許容し、")
    print("     それを超えたら v<4 がどれだけ下がっても不採用とする。")
    print("  ⚠️ 接触件数は使わない（罰にならない接触は無料・r=-0.29）。")
    print("  ⚠️ n が小さいので、符号が揃わなければ「判定不能」と書く（差なしではない）。")


if __name__ == "__main__":
    main()
