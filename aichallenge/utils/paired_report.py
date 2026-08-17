#!/usr/bin/env python3
"""A/B をペア内差分で判定する。

【なぜ作ったか・2026-08-17】
`night_report.py` は Mann-Whitney（**プール比較**）で判定していた。しかし A/A
（処置なしで両アームを同一設定にした帰無実験）で

    プール比較   p = **0.053**   ← 処置が無いのに有意すれすれ
    ペア内差分   p = 0.302

が出ている。走行は時間とともにドリフトする（マシンの状態・相手の挙動）ので、
**プールすると隣接した走行どうしの相関が「差」に見える**。
ペア内差分は 2026-08-14 に事前登録済みだったのに、実際には使われていなかった。

使い方:

    python3 aichallenge/utils/paired_report.py output/xxx.manifest

⚠️ ペアは manifest の**連続する2行**。night_ab.sh は A→B / B→A を交互に出すので、
   偶数行から2行ずつ取れば1ペアになる。どちらかが `valid=NO` ならペアごと落とす
   （片方だけ落とすとペアが壊れる）。
"""
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def wilcoxon(d):
    """符号付き順位検定の両側 p（正規近似）。d は差分の列。"""
    d = [x for x in d if x != 0]
    n = len(d)
    if n < 6:
        return float("nan"), n
    order = sorted(range(n), key=lambda i: abs(d[i]))
    ranks = [0.0] * n
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(d[order[j + 1]]) == abs(d[order[i]]):
            j += 1
        avg = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = avg
        i = j + 1
    wp = sum(r for r, x in zip(ranks, d) if x > 0)
    mu = n * (n + 1) / 4.0
    sd = math.sqrt(n * (n + 1) * (2 * n + 1) / 24.0)
    if sd == 0:
        return float("nan"), n
    z = (wp - mu) / sd
    p = math.erfc(abs(z) / math.sqrt(2.0))
    return p, n


def read_manifest(path):
    rows = []
    for ln in open(path):
        if ln.startswith("#") or not ln.strip():
            continue
        f = ln.rstrip("\n").split("\t")
        if len(f) < 7:
            continue
        # ⚠️ night_ab.sh は pen_sec と pen_n を**空白**区切りで1フィールドに書いている
        #    ので、ヘッダの9列に対して実データは8列しかない。列番号で valid を取ると
        #    ずれる（実際にずれて「有効0ペア」と出た）。値で探す。
        valid = "YES" if any(x.strip() == "YES" for x in f) else "NO"
        rows.append({"arm": f[0].strip(), "run": f[1].strip(),
                     "laps": f[4] if len(f) > 4 else "", "valid": valid})
    return rows


_WALL_CACHE = {}


def _wall_near(run_dir):
    """走行中に壁のそばに居た時間の割合[%]。占有格子の距離変換で測る。

    真値（result-details.json の wall 罰件数）との Spearman は **0.868**（走行中）。
    閾値 0.65m は「中心から壁まで」。⚠️ 占有格子は膨張している可能性が高く
    （0.65m に床が無く 0m にスパイクがある）、**接触時間そのものではない**。
    """
    import glob as _g
    import re as _r

    import numpy as np
    from PIL import Image
    from scipy.ndimage import distance_transform_edt

    import overtake_ab_report as _O
    if "dist" not in _WALL_CACHE:
        y = (_O.ENV / "occupancy_grid_map.yaml").read_text()
        _WALL_CACHE["org"] = [float(v) for v in _r.findall(r"^- ([-\d.]+)", y, _r.M)]
        _WALL_CACHE["res"] = float(_r.search(r"resolution: ([\d.]+)", y).group(1))
        img = np.array(Image.open(_O.ENV / "occupancy_grid_map.pgm"))
        _WALL_CACHE["dist"] = distance_transform_edt(~(img < 100)) * _WALL_CACHE["res"]
    dist = _WALL_CACHE["dist"]
    org, res = _WALL_CACHE["org"], _WALL_CACHE["res"]
    h, w = dist.shape
    bags = (_g.glob(os.path.join(run_dir, "d1/rosbag2_autoware*/*.mcap"))
            + _g.glob(os.path.join(run_dir, "d1/rosbag2_autoware.mcap")))
    if not bags:
        return {}
    ego, _ = _O.read_bag(bags[0])
    if len(ego) < 1000:
        return {}
    col = ((ego[:, 2] - org[0]) / res).astype(int)
    row = (h - 1 - (ego[:, 3] - org[1]) / res).astype(int)
    ok = (row >= 0) & (row < h) & (col >= 0) & (col < w)
    d = dist[row[ok], col[ok]]
    xy = ego[ok][:, 2:4]
    t = ego[ok, 0]
    # ⚠️【符号・2026-08-17 別セッションの指摘】`twist.linear.x` は**符号つき**なので、
    #    v >= 1.0 で絞ると**後退（脱出）がほぼ全部落ちる**（実測 REVERSE 比 2.9%）。
    #    脱出を含めて見るときは **|v|** を使うこと。両方出す。
    v = ego[ok, 1]
    va = abs(v)
    out = {
        "wall_near_frac": float(100.0 * ((d < 0.65) & (v >= 1.0)).mean()),
        "wall_near_absv": float(100.0 * ((d < 0.65) & (va >= 1.0)).mean()),
    }
    # ★副指標3: REVERSE 中に壁のそばに居た割合（基準 16.6%）
    rev = _gear_reverse(bags[0], t)
    if rev is not None and rev.any():
        out["rev_wall_frac"] = float(100.0 * (d[rev] < 0.65).mean())
        out["rev_frac"] = float(100.0 * rev.mean())
    # ★副指標2: s=280-300 で壁のそばに居た時間の割合
    s = _arc_of(xy)
    if s is not None:
        out["wall_s280_300"] = float(
            100.0 * ((d < 0.65) & (s >= 280.0) & (s < 300.0)).mean())
    return out


def _gear_reverse(bag, t_ref):
    """各 kinematic_state サンプル時刻で REVERSE ギアだったかの真偽配列。

    /control/command/gear_cmd は ros2idl のため mcap_ros2 で復号できない。CDR を直読み。
    レイアウト: 4B encapsulation + stamp(8) + uint8 report  → **offset 12**。
    値は DRIVE=2 / REVERSE=**20**（実測で確認）。
    """
    import struct

    import numpy as np
    from mcap.reader import make_reader
    ts, gv = [], []
    try:
        with open(bag, "rb") as f:
            for _sc, ch, rec in make_reader(f).iter_messages(
                    topics=["/control/command/gear_cmd"]):
                ts.append(rec.log_time / 1e9)
                gv.append(struct.unpack_from("<B", rec.data, 12)[0])
    except Exception:  # noqa: BLE001
        return None
    if len(ts) < 10:
        return None
    ts = np.array(ts)
    gv = np.array(gv)
    idx = np.searchsorted(ts, t_ref, side="right") - 1
    idx = np.clip(idx, 0, len(gv) - 1)
    return gv[idx] == 20


PIN_LO, PIN_HI = 1.30, 1.45   # 罰速度制限 1.39m/s に張り付いている帯
PIN_WINDOW_S = 6.4            # wall 罰の duration の中央値。これを「前窓」に使う


def _escape_metrics(log):
    """脱出の件数・時間と、★『開始後に新規に罰速度ピンが付いた』割合。

    ★副指標1（別セッションの依頼・2026-08-17）。(B) は脱出を伸ばす方向なので、
    延ばした結果として接触が増えていないかを同じ走行で確認する。
    ⚠️ 1.39ピンは**壁か他車かを区別しない**代理指標。
    ⚠️ 前窓は wall 罰の duration 中央 6.4秒。窓を変えると「新規」の割合は
       23-88% に動く（別セッション実測）ので、**窓を固定して比較すること**。
    """
    import re as _r
    txt = open(log, errors="ignore").read()
    ts = _r.compile(r"\[(\d+\.\d+)\]")
    ln_re = _r.compile(r"📤 出力: 出所=(\S+) .*?実車速=([-\d.]+)m/s")
    seq = []
    for line in txt.splitlines():
        m = ts.search(line)
        o = ln_re.search(line)
        if m and o:
            seq.append((float(m.group(1)), o.group(1), float(o.group(2))))
    if len(seq) < 50:
        return {}
    eps, cur = [], None
    for i, (t, src, v) in enumerate(seq):
        if "Escape" in src:
            if cur is None:
                cur = [i]
            cur.append(i)
        else:
            if cur and len(cur) >= 2:
                eps.append((cur[0], cur[-1]))
            cur = None
    if cur and len(cur) >= 2:
        eps.append((cur[0], cur[-1]))
    if not eps:
        return {"escape_n": 0}
    def pinned(i):
        return PIN_LO <= abs(seq[i][2]) <= PIN_HI
    newpin = 0
    for a, b in eps:
        t0 = seq[a][0]
        before = any(pinned(k) for k in range(a) if seq[k][0] >= t0 - PIN_WINDOW_S)
        during = any(pinned(k) for k in range(a, b + 1))
        if during and not before:
            newpin += 1
    # ★裾の指標（2026-08-17）。0-2周は稀すぎて26ペアでは検出できないが、
    #   |v|<0.1 の割合は tick 単位なので標本が多く、清走と崩れた回で **3.1% 対 11.3%**
    #   と分離が良い（別セッションが相手と閾値を揃えて実測）。相手は 2.8-3.7% で
    #   **我々の清走と区別がつかない**＝「能力の差ではなく、たまに壊れることの差」。
    vs = [abs(x[2]) for x in seq]
    slow01 = 100.0 * sum(1 for v in vs if v < 0.1) / len(vs)
    slow10 = 100.0 * sum(1 for v in vs if v < 1.0) / len(vs)
    return {
        "slow_frac_01": float(slow01),
        "slow_frac_10": float(slow10),
        "escape_n": len(eps),
        "escape_sec": float(sum(seq[b][0] - seq[a][0] for a, b in eps)),
        "escape_newpin_frac": float(100.0 * newpin / len(eps)),
        # ★操作チェック: B では「進捗なし」が半減し、「上限」が増えるはず
        "giveup_no_progress": txt.count("脱出を諦める(進捗なし)"),
        "giveup_cap": txt.count("脱出を諦める(上限)"),
    }


_ARC = {}


def _arc_of(xy):
    """各点を参照線の最寄り点へ落として弧長[m]を返す。"""
    import numpy as np

    import overtake_ab_report as _O
    if "s" not in _ARC:
        p = _O.ENV / "traj_mincurv_t48.csv"
        if not p.exists():
            return None
        rows = [ln.split(",") for ln in p.read_text().splitlines()[1:] if "," in ln]
        _ARC["s"] = np.array([float(r[0]) for r in rows])
        _ARC["xy"] = np.array([[float(r[1]), float(r[2])] for r in rows])
    R = _ARC["xy"]
    out = np.empty(len(xy))
    step = 4000
    for i in range(0, len(xy), step):
        chunk = xy[i:i + step]
        j = np.argmin(((chunk[:, None, :] - R[None, :, :]) ** 2).sum(2), axis=1)
        out[i:i + step] = _ARC["s"][j]
    return out


def metrics(run):
    """1走行ぶんの指標。ログが無ければ None。"""
    d = os.path.join("output", run)
    log = os.path.join(d, "d1/autoware.log")
    if not os.path.exists(log):
        return None
    out = {}
    try:
        from rearend_report import bt_counts
        c = bt_counts(d)
        if c:
            for k in ("commit", "commit_fast", "decline_tick", "sep_short_tick",
                      "interrupt", "laps", "race_sec", "sec_per_lap",
                      "worst_lap", "lap_spread"):
                if k in c:
                    out[k] = c[k]
            # 操作チェック用。事前登録どおり [寄り切り距離不足] が B で減ること。
            txt = open(log, errors="ignore").read()
            out["room_short_tick"] = txt.count("[寄り切り距離不足]")
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ bt_counts 失敗 {run}: {e}")
    # 壁の指標（bag が要るので重い。--wall を付けたときだけ）。
    # 【なぜ罰秒でなくこれか・2026-08-17】`result-details.json` の wall 罰秒は
    # ばらつきが大きい。占有格子で測った「壁の近くを走っている時間」は
    # **壁罰件数との Spearman が 0.868**（走行中・14走行）で、指標として鋭い。
    # ⚠️ 物理的な接触条件は d≈0 のほうが近い（0.65m に床が無く 0m にスパイクがある）。
    #    これは「接触時間」ではなく **「壁の近くを走っている時間」** と読むこと。
    if os.environ.get("PAIRED_WALL"):
        try:
            out.update(_wall_near(d))
        except Exception as e:  # noqa: BLE001
            print(f"  ⚠️ 壁指標 失敗 {run}: {e}")
    try:
        out.update(_escape_metrics(log))
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ 脱出指標 失敗 {run}: {e}")
    try:
        from approach_report import summarize
        s = summarize(log)
        if s:
            out["stopped_frac"] = s["stopped_frac"]
            out["n_ep"] = s["n_ep"]
            out["min_gap_med"] = s["min_gap_med"]
            out["brake_onset_gap_med"] = s["brake_onset_gap_med"]
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ summarize 失敗 {run}: {e}")
    return out


LABELS = [
    ("room_short_tick", "★操作チェック [寄り切り距離不足]", True),
    ("commit", "★着手回数", False),
    ("commit_fast", "★4m/s以上での着手", False),
    ("giveup_no_progress", "★操作チェック 諦め(進捗なし)", True),
    ("giveup_cap", "  諦め(上限)", False),
    ("escape_sec", "★脱出の合計秒", True),
    ("escape_n", "  脱出の回数", True),
    ("stopped_frac", "★接近中に止まった率", True),
    ("escape_newpin_frac", "★副1 脱出中の新規ピン%", True),
    ("wall_s280_300", "★副2 s280-300の壁のそば%", True),
    ("rev_wall_frac", "★副3 REVERSE中の壁のそば%", True),
    ("wall_near_frac", "壁のそば%(前進のみ)", True),
    ("wall_near_absv", "壁のそば%(|v|)", True),
    ("sec_per_lap", "★1周あたり秒", True),
    ("worst_lap", "★最悪ラップ秒（裾）", True),
    ("slow_frac_01", "★|v|<0.1 の割合%（裾）", True),
    ("slow_frac_10", "  |v|<1.0 の割合%", True),
    ("lap_spread", "  ラップの幅（裾）", True),
    ("race_sec", "総秒数", True),
    ("laps", "周回数", False),
    ("interrupt", "追い越しの中断", True),
    ("decline_tick", "見送り(全体)", True),
    ("min_gap_med", "最接近[m]", False),
    ("brake_onset_gap_med", "制動開始の車間[m]", False),
    ("n_ep", "接近回数", False),
]


def main(man):
    rows = read_manifest(man)
    pairs = []
    for i in range(0, len(rows) - 1, 2):
        a, b = rows[i], rows[i + 1]
        if a["arm"] == b["arm"]:
            print(f"  ⚠️ 同じアームが連続 ({a['run']}, {b['run']})。交互になっていない")
            continue
        if a["valid"] != "YES" or b["valid"] != "YES":
            continue
        pairs.append((a, b) if a["arm"] == "A" else (b, a))
    print(f"=== ペア内差分  有効 {len(pairs)}ペア / manifest {len(rows)}走行 ===\n")
    if not pairs:
        print("  有効なペアが無い")
        return
    data = []
    for a, b in pairs:
        ma, mb = metrics(a["run"]), metrics(b["run"])
        if ma and mb:
            data.append((ma, mb))
    print(f"  ログを読めたペア {len(data)}\n")
    print(f"  {'指標':>26s} {'A中央':>8s} {'B中央':>8s} {'差の中央':>9s} {'両側p':>7s}")
    for key, lab, lower_better in LABELS:
        d = [(mb[key] - ma[key]) for ma, mb in data
             if key in ma and key in mb
             and ma[key] == ma[key] and mb[key] == mb[key]]
        if len(d) < 3:
            continue
        va = [ma[key] for ma, mb in data if key in ma and ma[key] == ma[key]]
        vb = [mb[key] for ma, mb in data if key in mb and mb[key] == mb[key]]
        p, n = wilcoxon(d)
        mark = ""
        if p == p and p < 0.05:
            good = (statistics.median(d) < 0) == lower_better
            mark = "  ★有意(良)" if good else "  ⚠️有意(悪)"
        print(f"  {lab:>26s} {statistics.median(va):8.2f} {statistics.median(vb):8.2f} "
              f"{statistics.median(d):+9.2f} {p:7.3f}{mark}")
    print("\n  ⚠️ 判定は事前登録の順で行う。操作チェックが動いていなければ、"
          "主指標の差は変更の効果ではない。")
    print("  ⚠️ n を増やして消えるものは効果ではない（前例2件）。逐次的に覗いて止めない。")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
