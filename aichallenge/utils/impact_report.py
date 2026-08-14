#!/usr/bin/env python3
"""接触の瞬間を加速度の急変から拾い、幾何で「誰が誰に当てたか」を分ける。

なぜ罰では足りないか
--------------------
`penalty_by_kind` の crash は**罰が付いた接触**しか数えない。軽い接触は罰にならず
落ちるので、「追突が増えたが罰は増えていない」を見逃す。
またレース単位の件数しか取れず、幾何（前・後ろ・横・壁）が分からない。

判定の根拠
----------
車両の設定は a_min = -2.5 m/s²（[[mpc_speed_tuning_2026_07]]）なので、
**制御では -2.5 より強い減速は作れない**。その2倍を閾値に置けば、
残るのは外力＝接触だけになる。

    /localization/acceleration の accel.accel.linear.x < -5.0 m/s²
    1.5秒のデバウンス（1回の接触で複数tick出るのを1件にまとめる）

⚠️ 罰の `race_time` は使わない（ログ時刻へ ±5秒でしか対応しない）。
   加速度も他車位置も同じ bag の log_time なので、**時刻の対応づけが要らない**。

分類（接触の瞬間の、自車ヨー基準の相手位置）
    最寄り他車が VEH_NEAR 以内     … 車どうしの接触
        縦 > +0.5m → **追突（こちらが当てた）**
        縦 < -0.5m → 被追突（相手が当ててきた）
        それ以外   → 横
    それより遠い                   … 壁

使い方:
    python3 aichallenge/utils/impact_report.py output/20260814-095219
    python3 aichallenge/utils/impact_report.py --bag '~/ダウンロード/rosbag2_autoware(143).mcap'
"""
import argparse
import glob
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# --- 事前登録した閾値（走行前に固定） ---
IMPACT_ACC = -5.0      # [m/s^2] これより強い減速は制御では作れない（a_min=-2.5 の2倍）
DEBOUNCE_S = 1.5       # [s] 1回の接触を1件にまとめる
VEH_NEAR = 3.0         # [m] 中心間距離。これ以内なら車どうし、外なら壁
LON_SIGN = 0.5         # [m] 縦の符号を判定する不感帯


def load_accel(path):
    """(t, ax) の列。log_time で bag 内の他トピックとそのまま揃う。"""
    from mcap_ros2.reader import read_ros2_messages
    out = []
    for m in read_ros2_messages(path, topics=["/localization/acceleration"]):
        out.append((m.log_time_ns / 1e9, m.ros_msg.accel.accel.linear.x))
    out.sort()
    return out


def impacts(bag):
    from encounter_report import load_bag
    import numpy as np
    acc = load_accel(bag)
    if not acc:
        return None
    ego, others = load_bag(bag)
    if len(ego) < 50:
        return None
    T = np.array([e[0] for e in ego])

    # 閾値越えをデバウンスして「接触の瞬間」の列にする
    events, last = [], -1e9
    for t, ax in acc:
        if ax < IMPACT_ACC and t - last > DEBOUNCE_S:
            events.append((t, ax))
            last = t

    out = []
    for t, ax in events:
        j = int(np.clip(np.searchsorted(T, t), 1, len(ego) - 2))
        x, y, v = ego[j][1], ego[j][2], ego[j][3]
        # ヨーは前後の点から。1点先だと停止時に不定になるので数点使う
        k = min(j + 3, len(ego) - 1)
        i0 = max(j - 3, 0)
        psi = math.atan2(ego[k][2] - ego[i0][2], ego[k][1] - ego[i0][1])
        best = None
        for pts in others.values():
            if not pts:
                continue
            R = np.array([q[0] for q in pts])
            i = int(np.clip(np.searchsorted(R, t), 0, len(pts) - 1))
            dx, dy = pts[i][1] - x, pts[i][2] - y
            d = math.hypot(dx, dy)
            if best is None or d < best[0]:
                lon = math.cos(psi) * dx + math.sin(psi) * dy
                lat = -math.sin(psi) * dx + math.cos(psi) * dy
                best = (d, lon, lat)
        if best is None or best[0] > VEH_NEAR:
            kind = "壁"
            d = lon = lat = float("nan") if best is None else best[0]
            if best is not None:
                d, lon, lat = best
        else:
            d, lon, lat = best
            kind = ("追突" if lon > LON_SIGN else
                    "被追突" if lon < -LON_SIGN else "横")
        out.append(dict(t=t, ax=ax, kind=kind, d=d, lon=lon, lat=lat, v=abs(v)))
    return out


def summarize(name, ev):
    if ev is None:
        print(f"  {name}: bag が読めない")
        return None
    import statistics
    c = {k: [e for e in ev if e["kind"] == k] for k in ("追突", "被追突", "横", "壁")}
    print(f"  {name:22s} 接触 {len(ev):3d}   "
          + "  ".join(f"{k} {len(c[k]):2d}" for k in ("追突", "被追突", "横", "壁")))
    if c["追突"]:
        print(f"      追突時: 自車速 中央 {statistics.median([e['v'] for e in c['追突']]):.2f}m/s"
              f"  縦 中央 {statistics.median([e['lon'] for e in c['追突']]):+.2f}m"
              f"  減速 中央 {statistics.median([e['ax'] for e in c['追突']]):.1f}m/s²")
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*", help="output/<run> のディレクトリ")
    ap.add_argument("--bag", action="append", default=[], help="mcap を直接指定")
    a = ap.parse_args()
    print(f"=== 接触レポート  閾値 {IMPACT_ACC} m/s² / デバウンス {DEBOUNCE_S}s "
          f"/ 車両判定 {VEH_NEAR}m")
    for r in a.runs:
        b = glob.glob(os.path.join(r.rstrip("/"), "d1/rosbag2_autoware/*.mcap"))
        if not b:
            print(f"  {r}: bag なし")
            continue
        summarize(os.path.basename(r.rstrip("/")), impacts(b[0]))
    for b in a.bag:
        b = os.path.expanduser(b)
        summarize(os.path.basename(b), impacts(b))


if __name__ == "__main__":
    main()
