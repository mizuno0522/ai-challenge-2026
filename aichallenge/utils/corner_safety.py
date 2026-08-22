#!/usr/bin/env python3
"""関門B の集計器: 出所別・コーナーでの車体4隅クリアランスを出す。

なぜこの形か
------------
壁は**件数で測れない**（同じ走行が標本間隔で 5件↔8件 に変わる）。連続量で見ると、
中央値は全走行 1.43-1.61m でほぼ動かず弁別しない。動くのは **p10** と
**0.15m未満に居た時間の割合**（ピアの実測・[[wall_metric_use_p10_not_contact_count]]）。

さらに出所で完全に分かれる（ピア・9走行）:
    🔄Overtake  隅p10 0.30m  <0.15m 4.1%
    🚗💨Follow   隅p10 0.30m  <0.15m 2.8%
    ↩️Lane       隅p10 0.60m  <0.15m 0.0%   ← 通常巡航では接触ゼロ
＝ **低速コーナーの壁は追い越し中と追従中でしか起きていない。**

使い方:
    python3 corner_safety.py output/20260822-xxxxxx [...]
"""
import json
import math
import re
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ENV = ("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
       "multi_purpose_mpc_ros/env/final_ver3/")
CORNERS = [(1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)]
KAPPA_TH = 0.08          # コーナーの定義（ピアと同じ）
TIGHT = 0.15             # 「詰まっている」の閾値[m]

_occ = np.array(Image.open(ENV + "occupancy_grid_map.pgm")) < 128
_H, _W = _occ.shape
_RES, _OX, _OY = 0.1, 89608.69387016428, 43117.15165326744
_DIST = distance_transform_edt(~_occ) * _RES
_line = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_LX, _LY, _KAP = _line[:, 1], _line[:, 2], np.abs(_line[:, 4])


def _clearance(x, y):
    c = np.clip(((x - _OX) / _RES).astype(int), 0, _W - 1)
    r = np.clip((_H - 1 - (y - _OY) / _RES).astype(int), 0, _H - 1)
    return _DIST[r, c]


def _sources(log_text):
    """bt_navigator の `📤 出力: 出所=...` から (時刻, 出所) を取る。"""
    out = []
    for t, src in re.findall(r"\[(\d{10}\.\d+)\][^\n]*📤 出力: 出所=(\S+)", log_text):
        out.append((float(t), src))
    return out


def _validity(run):
    """走行が比較に使えるか。⚠️ 判定は lap_count で行う。

    ⚠️【awsim.log の行数は使えない・2026-08-22 実測で反証】成功走行も失敗走行も
       **全部きっかり31行**で、1ビットも区別しない（ピアが6走行で較正）。
    ⚠️【結果ファイルの場所が構成で違う】eval(1台) は `d1/result-summary.json`、
       2台走行は **トップの `result-summary.json` と `d1-result-details.json`**。
       前者だけを見て「結果なし＝0周」と誤判定した（実際は6周完走していた）。
    """
    import os
    for cand in (f"{run}/d1-result-details.json", f"{run}/d1/result-summary.json"):
        if not os.path.exists(cand):
            continue
        j = json.load(open(cand))
        v = j if "lap_count" in j else j.get("vehicles", [{}])[0]
        return int(v.get("lap_count", 0)), bool(v.get("finished", False))
    return 0, False


def analyse(run):
    laps, fin = _validity(run)
    if laps < 1:
        print(f"\n{run.split('/')[-1]}  ⚠️ 自車が0周＝比較に使えない")
        return

    bag = f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap"
    log = open(f"{run}/d1/autoware.log", errors="replace").read()
    T, X, Y, P, V = [], [], [], [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = None
        for sch, ch, m in rd.iter_messages(topics=["/localization/kinematic_state"]):
            if dec is None:
                dec = DecoderFactory().decoder_for("cdr", sch)
            d = dec(m.data)
            p, q = d.pose.pose.position, d.pose.pose.orientation
            T.append(m.log_time * 1e-9); X.append(p.x); Y.append(p.y)
            P.append(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z)))
            V.append(d.twist.twist.linear.x)
    if len(T) < 100:
        print(f"{run}: 軌跡が短すぎる"); return
    T, X, Y, P, V = map(np.array, (T, X, Y, P, V))

    clr = np.full(len(T), 9.0)
    for dx, dy in CORNERS:
        clr = np.minimum(clr, _clearance(X + dx * np.cos(P) - dy * np.sin(P),
                                         Y + dx * np.sin(P) + dy * np.cos(P)))
    # 参照線への投影で曲率を引く
    idx = [int(np.argmin((_LX - x) ** 2 + (_LY - y) ** 2)) for x, y in zip(X, Y)]
    kap = _KAP[np.array(idx)]

    src_ev = _sources(log)
    src = np.array(["?"] * len(T), dtype=object)
    if src_ev:
        st = np.array([e[0] for e in src_ev])
        for i, t in enumerate(T):
            j = int(np.searchsorted(st, t) - 1)
            if 0 <= j < len(src_ev) and t - st[j] < 2.0:
                src[i] = src_ev[j][1]

    corner = (kap > KAPPA_TH) & (V > 0.3)
    dt = float(np.median(np.diff(T)))
    print(f"\n{run.split('/')[-1]}  コーナー標本 {corner.sum()} / 全 {len(T)}")
    print(f"  {'出所':<22} {'n':>6} {'隅p50':>7} {'隅p10':>7} {'<0.15m':>8} {'速度中央':>9}")
    # 【復帰済は主指標から外す・2026-08-22】
    # ⚠️ 既存ログで検証したところ、`<0.15m` 滞在の **21.8% が ↩️Lane(復帰済) に集中**し、
    #    他の出所はすべて 0.0% だった（隅p10 0.00m・速度中央1.54m/s＝**壁に触れたまま
    #    這っている**状態）。これは「壁に寄る性能」ではなく「**壁に当たった後の状態**」で、
    #    脱出が多い側が自動的に悪く見える。母集団が違えば同じ指標が別の現象を映す。
    #    主指標（全体）からは外し、別枠で報告する。
    RECOVERED = "↩️Lane(復帰済)"
    live = corner & (src != RECOVERED)
    for name in ["全体(復帰済を除く)"] + sorted({s for s in src[corner] if s != "?"}):
        m = live if name.startswith("全体") else corner & (src == name)
        if m.sum() < 30:
            continue
        c = clr[m]
        print(f"  {name:<22} {m.sum():6d} {np.median(c):6.2f}m {np.percentile(c,10):6.2f}m "
              f"{100*np.mean(c<TIGHT):7.1f}% {np.median(V[m]):8.2f}")


if __name__ == "__main__":
    for r in sys.argv[1:]:
        analyse(r.rstrip("/"))
