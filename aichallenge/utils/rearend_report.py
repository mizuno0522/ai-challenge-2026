#!/usr/bin/env python3
"""真後ろからの追突（crash 罰）を測る。

なぜ専用の器が要るか
--------------------
2026-08-14 の棚卸し（152レース）:

    wall  1888件（1件 中央 6.2秒・計 16848秒）
    crash   97件（1件 中央 10.0秒・計  1019秒）

件数は wall が圧倒的だが、**crash が出たレースの罰秒は中央 142.6 秒**、
出なかったレースは **67.9 秒**。crash は「起きたら重い」事象で、
利用者の言う「真後ろからの追突が勝敗を握る」はこの構造と一致する。

## ⚠️ 罰の時刻は使えない

`penalty_events[].race_time` はログ時刻へ **±5秒（一致率48%）** でしか対応しない。
これで場所やモードを帰属させると誤る（2026-08-13 に「45%が通常レーン」という
誤った結論を出した）。したがって:

    ・**件数と秒数だけ**を result-details.json から取る（レース単位なので正確）
    ・**幾何は bag だけ**から取る（時刻の対応づけが要らない）

の2本立てにする。両者を突き合わせない。

## 幾何の実測（8走行・接近42件、bagのみ）

    相手が前方 90% / 後方 10%      ＝ **追突しているのはこちら**
    縦 中央 +2.10m  |横| 中央 1.18m
    自車速 4.87 m/s ← 0.3秒前 4.81 m/s   ＝ **接触直前に減速していない**

最後の1行が機構。「前に遅い車が居るのに減速しない」を副指標に置く。

使い方:
    python3 aichallenge/utils/rearend_report.py output/20260814-0838*
    python3 aichallenge/utils/rearend_report.py --manifest output/night_xxx.manifest
    python3 aichallenge/utils/rearend_report.py --manifest m.manifest --arms   # A/B 比較
"""
import argparse
import glob
import json
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# --- 事前登録した閾値（走行前に固定。あとから動かさない） ---
APPROACH_ENTER = 3.0   # [m] 中心間距離がこれを下回ったら接近エピソード開始
APPROACH_EXIT = 4.5    # [m] これを上回ったら終了（ヒステリシス）
CONTACT_DIST = 1.8     # [m] これ以下まで詰まったら接触相当
AHEAD_LON = 0.3        # [m] 自車ヘディング系で相手がこれ以上前なら「前方」
AHEAD_LAT = 2.5        # [m] 横がこれを超えたら別レーン扱いで対象外
BRAKE_WINDOW = 1.5     # [s] 最接近の何秒前から減速を見るか
BRAKE_MIN = 0.5        # [m/s] この幅より落ちていなければ「減速していない」

# --- ⚠️ 探索的な指標（事前登録ではない・2026-08-14 に race140 を見た後で追加） ---
# ピアの依頼。ゲートを 1.20 へ下げた初戦で s=180-200 に 174.6秒の膠着が出て、
# その 75秒の中心間の横分離が中央 0.42m・車幅未満が 97% だった。
# 「下げると車体が重なったまま解けない」を定量化する。
# 主指標・事前登録済みの副指標とは**分けて報告する**。有意でも「予測が当たった」とは書かない。
INTERLOCK_LAT = 1.45   # [m] 車幅。中心間の横分離がこれ未満なら車体が重なりうる
INTERLOCK_NEAR = 5.0   # [m] 中心間距離。遠くの車を数えないための足切り
# ⚠️ 探索的（2026-08-14 夜、ピアの依頼で追加）。真後ろに張り付いている時間。
# ピアの実測: 追走の車間と結果が一直線に対応した
#   race145(最良299.8s) 真後ろ3m未満 0.8秒/自車速6.80 → race147(負け402.9s) 23.0秒/0.87
# follow_hold_gap は 6.0m だが実測の gap は p10 で 2.1m ＝ 目標を守れていない。
# 「追突件数」が動く理由が車間なら、指標としてはこちらが上流。
TAILGATE_D = 3.0       # [m] 中心間距離
TAILGATE_LAT = 1.45    # [m] 車幅。これ未満なら真後ろ（横に並んでいない）


def penalties(run):
    """罰の件数と秒数。時刻は使わないのでレース単位で正確。"""
    f = os.path.join(run, "d1-result-details.json")
    try:
        d = json.load(open(f))
    except Exception:
        return None
    out = {"total_sec": d.get("penalty_total_seconds", 0.0),
           "total_n": d.get("penalty_count", 0),
           "laps": len(d.get("laps", []))}
    # ⚠️ 1件の秒数のキーは `duration`（`seconds` ではない。2026-08-14 に踏んだ）。
    #    種別の集計は公式が `penalty_by_kind` を出しているのでそれを正とし、
    #    無い版のときだけイベントから数える。
    kinds = d.get("penalty_by_kind") or {}
    for kind in ("wall", "crash", "over"):
        if kind in kinds:
            out[kind + "_n"] = kinds[kind].get("count", 0)
            out[kind + "_sec"] = kinds[kind].get("total_seconds", 0.0)
        else:
            ev = [p for p in d.get("penalty_events", []) if p.get("kind") == kind]
            out[kind + "_n"] = len(ev)
            out[kind + "_sec"] = sum(p.get("duration", 0.0) for p in ev)
    return out


def bt_counts(run):
    """BT のログから着手/見送りを数える。定義を曖昧にしないため生の件数で出す。

    実際の行（2026-08-14 確認）:
      🔥 前方 0.00m のライバルを捕捉。追い越しロジックを許可します。   ← tick ごと
      🔎 着手見送り: [分離不足] (gap=38.7m, sep=1.16m/1.20m, ...)       ← tick ごと
      🔄 Overtaking. offset -2.15/0.00m (... gap=4.02m, closing=-4.45m/s ...)  ← tick ごと

    ⚠️【2026-08-17 訂正】着手を `OVERTAKE ACTIVE:` で数えていたのは**誤り**。
      これは bt_navigator_node.cpp:985 の **ノード起動時の設定バナー**で、
      実戦42本すべてで **ちょうど1件/本**（＝走行内容に依らない定数）。
      A/B の副指標「着手 1.00 → 1.00 回/本」は差が出ないのではなく
      **構造上つねに 1.00** で、何も測っていなかった。
      正しい着手＝`🔄 Overtaking.` 行の**連続塊の先頭**（2秒以上の空白で区切る）。
      実戦42本で **21.9回/本**（速度4.0m/s以上での着手も 10.1回/本ある）。
      → 「速度が乗った状態では着手できない」という仮説も、これで**否定**される。
    """
    f = os.path.join(run, "d1/autoware.log")
    try:
        txt = open(f, errors="ignore").read()
    except Exception:
        return None
    # ★★ 進行の指標（2026-08-15 未明、利用者の指摘で追加。走行の途中で登録）
    #    「チキンになるのは本末転倒」。罰が減っても遅くなれば負ける。
    #    罰・接触の指標だけでは「安全になった」と「臆病になった」が区別できない。
    #    6周に要した秒数（＝レースの結果そのもの）を co-primary に置く。
    #    ⚠️ 打ち切られた走行は周回数が違うので **1周あたりの秒数**も併記する。
    import re as _re2
    laps = [float(x) for x in _re2.findall(r"Lap \d completed! Lap time: ([\d.]+)", txt)]
    # ★追い越しの中断（2026-08-14 夜、ピアの依頼で追加）
    # 緊急制動を早く発火させると「横クリアランスを稼ぐ前に止まる」方向に働く。
    # overtake_time_to_collision が 1.0秒と短いのは永久デッドロックを避けるためで、
    # そこを削ると **追突は減っても中断が増えて総損失が悪化する**可能性がある。
    # これが本命のリスクなので必ず測る。
    # 定義: 📤 出力の「出所」が 🔄Overtake から 🛑EmergencyStop へ切り替わった回数。
    # ⚠️ 📤 は 500ms スロットルなので絶対数は過小。両アーム同条件なので比較には使える。
    import re as _re
    srcs = _re.findall(r"出所=(\S+)", txt)
    interrupt = sum(1 for i in range(1, len(srcs))
                    if "Overtake" in srcs[i - 1] and "EmergencyStop" in srcs[i])
    # 着手＝🔄 Overtaking. の連続塊の先頭。2秒以上あいたら別の着手とみなす。
    # 併せて「速度が乗った状態(>=4.0m/s)での着手」も出す。臆病化の検査に使う。
    ot_ts = [(float(t), float(v))
             for t, v in _re.findall(
                 r"\[(\d+\.\d+)\].*?🔄 Overtaking\..*?ego_speed=([\d.]+)m/s", txt)]
    commit = 0
    commit_fast = 0
    prev = -1e9
    for t, v in ot_ts:
        if t - prev > 2.0:
            commit += 1
            if v >= 4.0:
                commit_fast += 1
        prev = t
    return {
        "detect_tick": txt.count("🔥 前方"),
        "decline_tick": txt.count("🔎 着手見送り"),
        "sep_short_tick": txt.count("[分離不足]"),
        "commit": commit,
        "commit_fast": commit_fast,
        "banner": txt.count("OVERTAKE ACTIVE:"),  # 起動バナー。1でなければログ欠損
        "ot_tick": sum(1 for x in srcs if "Overtake" in x),
        "es_tick": sum(1 for x in srcs if "EmergencyStop" in x),
        "interrupt": interrupt,
        "laps": len(laps),
        # ★裾で判定する（2026-08-17）。相手との差は中央値ではなく裾にある:
        #   我々の停滞区間(>=10秒)は 清走 0件 / 崩れた回 4-5件、相手 0-1件/レース。
        #   ＝ 相手は「我々の良い回」と同水準で、**我々の悪い回だけが外れている**。
        #   ペア内差分の中央値で見ると裾の改善は埋もれるので、最悪ラップを併記する。
        #   利用者の方針 [[stability_beats_speed]]「判定は平均でなく最悪ラップ・分散・失点数で」。
        "worst_lap": max(laps) if laps else float("nan"),
        "lap_spread": (max(laps) - min(laps)) if len(laps) > 1 else float("nan"),
        "race_sec": sum(laps) if laps else float("nan"),
        "sec_per_lap": (sum(laps) / len(laps)) if laps else float("nan"),
    }


def approaches(run):
    """bag だけから、前方の相手へ詰めたエピソードを拾う。"""
    from encounter_report import load_bag
    b = glob.glob(os.path.join(run, "d1/rosbag2_autoware/*.mcap"))
    if not b:
        return None
    try:
        ego, others = load_bag(b[0])
    except Exception:
        return None
    if len(ego) < 100:
        return None
    import numpy as np
    eps = []
    interlock_s = 0.0   # 探索的: 近接かつ横分離が車幅未満だった秒数
    near_s = 0.0        # その母数（近接していた秒数）
    tail_s = 0.0        # 探索的: 真後ろ3m以内に張り付いた秒数
    tail_v = []         # そのときの自車速
    for pts in others.values():
        if len(pts) < 50:
            continue
        R = np.array([q[0] for q in pts])
        cur = None
        for j in range(3, len(ego) - 3):
            t, x, y, v = ego[j][0], ego[j][1], ego[j][2], ego[j][3]
            i = int(np.clip(np.searchsorted(R, t), 0, len(pts) - 1))
            dx, dy = pts[i][1] - x, pts[i][2] - y
            d = math.hypot(dx, dy)
            k = min(j + 3, len(ego) - 1)
            psi = math.atan2(ego[k][2] - y, ego[k][1] - x)
            lon = math.cos(psi) * dx + math.sin(psi) * dy
            lat = -math.sin(psi) * dx + math.cos(psi) * dy
            ahead = lon > AHEAD_LON and abs(lat) < AHEAD_LAT
            # 探索的: 近接している間、横分離が車幅を下回っていた時間
            if d < INTERLOCK_NEAR:
                dt = ego[j + 1][0] - t
                if 0.0 < dt < 1.0:      # 欠測でtickが飛んだぶんは数えない
                    near_s += dt
                    if abs(lat) < INTERLOCK_LAT:
                        interlock_s += dt
                    # 真後ろ＝相手が前方(lon>0)で、横に並んでいない
                    if d < TAILGATE_D and abs(lat) < TAILGATE_LAT and lon > 0.0:
                        tail_s += dt
                        tail_v.append(abs(v))
            if cur is None:
                if d < APPROACH_ENTER and ahead:
                    cur = dict(dmin=d, tmin=t, jmin=j, lat=lat, v=abs(v))
            else:
                if d < cur["dmin"]:
                    cur.update(dmin=d, tmin=t, jmin=j, lat=lat, v=abs(v))
                if d > APPROACH_EXIT:
                    eps.append(cur)
                    cur = None
        if cur is not None:
            eps.append(cur)
    # 最接近の前 BRAKE_WINDOW 秒での速度低下
    T = [e[0] for e in ego]
    for e in eps:
        j = e["jmin"]
        i0 = j
        while i0 > 0 and T[j] - T[i0] < BRAKE_WINDOW:
            i0 -= 1
        vpre = max(abs(ego[q][3]) for q in range(i0, j + 1)) if j > i0 else e["v"]
        e["brake"] = vpre - e["v"]
    return {"eps": eps, "interlock_s": interlock_s, "near_s": near_s,
            "tail_s": tail_s,
            "tail_v": statistics.median(tail_v) if tail_v else float("nan")}


def summarize(runs, label="", nobag=False):
    pen, ap, bt, lock, tail = [], [], [], [], []
    for r in runs:
        p = penalties(r)
        if p:
            pen.append(p)
        c = bt_counts(r)
        if c:
            bt.append(c)
        if nobag:
            continue
        e = approaches(r)
        if e is not None:
            ap.append((r, e["eps"]))
            lock.append((e["interlock_s"], e["near_s"]))
            tail.append((e["tail_s"], e["tail_v"]))
    if not pen:
        print(f"  {label}: 読めた走行なし")
        return None
    n = len(pen)
    cn = [p["crash_n"] for p in pen]
    cs = [p["crash_sec"] for p in pen]
    ts = [p["total_sec"] for p in pen]
    withc = sum(1 for x in cn if x > 0)
    print(f"  {label}走行 {n} 本"
          f"（bag 読めた {len(ap)} 本）")
    print(f"    罰秒 全体   中央 {statistics.median(ts):7.1f}  平均 {statistics.mean(ts):7.1f}")
    print(f"    **crash    {sum(cn)}件 / {n}本 = {sum(cn)/n:.2f}件/本**"
          f"   秒 中央 {statistics.median(cs):.1f} 平均 {statistics.mean(cs):.1f}"
          f"   出た走行 {withc}/{n}")
    print(f"    wall       {sum(p['wall_n'] for p in pen)}件"
          f" = {sum(p['wall_n'] for p in pen)/n:.2f}件/本"
          f"   秒 平均 {statistics.mean([p['wall_sec'] for p in pen]):.1f}")
    if ap:
        allep = [e for _, es in ap for e in es]
        if allep:
            contact = [e for e in allep if e["dmin"] < CONTACT_DIST]
            nobrake = [e for e in allep if e["brake"] < BRAKE_MIN]
            print(f"    前方への接近 {len(allep)}件 = {len(allep)/len(ap):.1f}件/本"
                  f"   最接近 中央 {statistics.median([e['dmin'] for e in allep]):.2f}m")
            print(f"      接触相当(<{CONTACT_DIST}m) {len(contact)}件"
                  f" = {100*len(contact)/len(allep):.0f}%")
            print(f"      **減速せず接近(<{BRAKE_MIN}m/s) {len(nobrake)}件"
                  f" = {100*len(nobrake)/len(allep):.0f}%**"
                  f"   減速幅 中央 {statistics.median([e['brake'] for e in allep]):.2f}m/s")
        else:
            print("    前方への接近 0件")
    if bt:
        m = len(bt)
        det = sum(c["detect_tick"] for c in bt)
        print(f"    BT: 🔥検知 {det/m:.0f} tick/本   🔎見送り "
              f"{sum(c['decline_tick'] for c in bt)/m:.0f} tick/本"
              f"（うち[分離不足] {sum(c['sep_short_tick'] for c in bt)/m:.0f}）"
              f"   着手 {sum(c['commit'] for c in bt)/m:.2f} 回/本")
        _ok = [c for c in bt if c["laps"] >= 6]
        print(f"    ★**6周に要した秒数 中央 "
              f"{statistics.median([c['race_sec'] for c in _ok]):.1f}s "
              f"({len(_ok)}/{m}本が6周完走)**   "
              f"1周あたり 中央 {statistics.median([c['sec_per_lap'] for c in bt]):.1f}s")
        print(f"        🔄Overtake {sum(c['ot_tick'] for c in bt)/m:.0f} tick"
              f"   🛑EmergencyStop {sum(c['es_tick'] for c in bt)/m:.0f} tick"
              f"   ★**中断 {sum(c['interrupt'] for c in bt)/m:.2f} 回/本**")
    if lock:
        il = [x[0] for x in lock]
        print(f"    ⚠️探索的（事前登録ではない）: 近接(<{INTERLOCK_NEAR}m)かつ"
              f"横分離<{INTERLOCK_LAT}m の時間 中央 {statistics.median(il):.1f}s/本"
              f"（近接の総時間 中央 {statistics.median([x[1] for x in lock]):.1f}s、"
              f"うち {100*sum(il)/max(1e-9, sum(x[1] for x in lock)):.0f}%）")
    if tail:
        tv = [x[1] for x in tail if x[1] == x[1]]
        print(f"    ⚠️探索的: **真後ろ({TAILGATE_D}m以内・|横|<{TAILGATE_LAT}m)の滞在** "
              f"中央 {statistics.median([x[0] for x in tail]):.1f}s/本"
              + (f"  そのときの自車速 中央 {statistics.median(tv):.2f}m/s" if tv else ""))
    return dict(n=n, crash_n=cn, crash_sec=cs, total=ts, lock=[x[0] for x in lock],
                tail=[x[0] for x in tail],
                wall_n=[p["wall_n"] for p in pen],
                wall_sec=[p["wall_sec"] for p in pen],
                eps=[e for _, es in ap for e in es], nbag=len(ap), bt=bt)


def poisson_need_n(la, lb):
    """件数（Poisson）で la→lb の差を両側5%・検出力80%で見るのに要る各アーム本数。"""
    if la <= 0 or abs(la - lb) < 1e-9:
        return float("inf")
    lbar = (la + lb) / 2.0
    z = (1.96 * math.sqrt(2 * lbar) + 0.84 * math.sqrt(la + lb)) ** 2
    return z / (la - lb) ** 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--manifest")
    ap.add_argument("--arms", action="store_true", help="manifest の A/B で分けて比較")
    ap.add_argument("--all", action="store_true", help="無効な走行も含める")
    ap.add_argument("--nobag", action="store_true",
                    help="bag を読まない（罰とBTログだけ。速い・走行中でも安全）")
    a = ap.parse_args()

    if a.manifest:
        import night_report
        rows = night_report.read(a.manifest)
        if not a.all:
            rows = [r for r in rows if r["valid"]]
        if a.arms:
            groups = {}
            for r in rows:
                groups.setdefault(r["arm"], []).append(f"output/{r['run']}")
        else:
            groups = {"": [f"output/{r['run']}" for r in rows]}
    else:
        groups = {"": [r.rstrip("/") for r in a.runs]}

    print("=== 追突（crash 罰）レポート  事前登録した閾値: "
          f"接近<{APPROACH_ENTER}m 接触<{CONTACT_DIST}m 減速窓{BRAKE_WINDOW}s")
    out = {}
    for k in sorted(groups):
        print(f"\n[{k or 'all'}]")
        s = summarize(groups[k], "", nobag=a.nobag)
        if s:
            out[k] = s

    if len(out) == 2:
        (na, sa), (nb, sb) = sorted(out.items())
        la = sum(sa["crash_n"]) / sa["n"]
        lb = sum(sb["crash_n"]) / sb["n"]
        print(f"\n===== {na} → {nb}")
        print(f"  crash 件/本  {la:.2f} → {lb:.2f}")
        from night_report import mannwhitney
        u, p = mannwhitney(sa["crash_sec"], sb["crash_sec"])
        print(f"  crash 秒     中央 {statistics.median(sa['crash_sec']):.1f} → "
              f"{statistics.median(sb['crash_sec']):.1f}   両側 p = {p:.3f}"
              f"   {'有意' if p < 0.05 else '有意でない'}")
        # ★ 罰秒を wall と crash に分ける（ピアの依頼・2026-08-14）。
        #   接触が増えて 5km/h に固定され、その間に壁へ寄って wall が増える経路が
        #   一番の危険なので、総罰秒だけ見ていると取り違える。
        uw, pwl = mannwhitney(sa["wall_sec"], sb["wall_sec"])
        print(f"  wall 秒      中央 {statistics.median(sa['wall_sec']):.1f} → "
              f"{statistics.median(sb['wall_sec']):.1f}   両側 p = {pwl:.3f}"
              f"   {'有意' if pwl < 0.05 else '有意でない'}"
              f"   ★増えたら失敗")
        u2, p2 = mannwhitney(sa["total"], sb["total"])
        print(f"  罰秒 全体    中央 {statistics.median(sa['total']):.1f} → "
              f"{statistics.median(sb['total']):.1f}   両側 p = {p2:.3f}"
              f"   {'有意' if p2 < 0.05 else '有意でない'}")
        for key, name in (("race_sec", "★6周の秒数"), ("sec_per_lap", "★1周あたり秒")):
            if sa.get("bt") and sb.get("bt"):
                va = [c[key] for c in sa["bt"] if c[key] == c[key]
                      and (key != "race_sec" or c["laps"] >= 6)]
                vb = [c[key] for c in sb["bt"] if c[key] == c[key]
                      and (key != "race_sec" or c["laps"] >= 6)]
                if va and vb:
                    _u, _p = mannwhitney(va, vb)
                    print(f"  {name:14s} 中央 {statistics.median(va):7.1f} → "
                          f"{statistics.median(vb):7.1f}   両側 p = {_p:.3f}"
                          f"   {'有意' if _p < 0.05 else '有意でない'}"
                          f"   ★遅くなったら失敗")
        if sa.get("lock") and sb.get("lock"):
            ul, pl = mannwhitney(sa["lock"], sb["lock"])
            print(f"  ⚠️探索的 横分離<{INTERLOCK_LAT}m の時間  中央 "
                  f"{statistics.median(sa['lock']):.1f} → {statistics.median(sb['lock']):.1f} s/本"
                  f"   両側 p = {pl:.3f}   （事前登録ではない。予測の的中とは書かない）")
        if sa.get("tail") and sb.get("tail"):
            ut, pt = mannwhitney(sa["tail"], sb["tail"])
            print(f"  ⚠️探索的 真後ろ{TAILGATE_D}m以内の滞在  中央 "
                  f"{statistics.median(sa['tail']):.1f} → {statistics.median(sb['tail']):.1f} s/本"
                  f"   両側 p = {pt:.3f}   （事前登録ではない）")
        for key, name in (("detect_tick", "🔥検知"), ("sep_short_tick", "[分離不足]"),
                          ("commit", "着手"), ("commit_fast", "★4m/s以上での着手"),
                          ("ot_tick", "🔄Overtake滞在"),
                          ("es_tick", "🛑EmergencyStop滞在"),
                          ("interrupt", "★追い越しの中断")):
            if sa.get("bt") and sb.get("bt"):
                va = sum(c[key] for c in sa["bt"]) / len(sa["bt"])
                vb = sum(c[key] for c in sb["bt"]) / len(sb["bt"])
                print(f"  {name:12s} {va:8.2f} → {vb:8.2f} /本")
        if la > 0:
            print(f"  → 観測 {la:.2f}件/本 なら **半減**を見るのに各アーム "
                  f"{poisson_need_n(la, la/2):.0f} 本、"
                  f"3割減なら {poisson_need_n(la, la*0.7):.0f} 本")
    elif len(out) == 1:
        s = next(iter(out.values()))
        la = sum(s["crash_n"]) / s["n"]
        print(f"\n===== 事象率の見積もり（単一設定 {s['n']} 本）")
        print(f"  crash {la:.2f} 件/本")
        if la > 0:
            for frac, name in ((0.5, "半減"), (0.7, "3割減")):
                print(f"    {name}を検出: 各アーム {poisson_need_n(la, la*frac):.0f} 本"
                      f"（1本9.3分 → {poisson_need_n(la, la*frac)*2*9.3/60:.1f} 時間）")
        else:
            print("  ⚠️ 事象が0件。この設定では追突のA/Bは成立しない。増幅が要る。")


if __name__ == "__main__":
    main()
