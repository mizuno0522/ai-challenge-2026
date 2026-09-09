"""楔の型の比率を数える（09-10・duel4_wedge2 の判定を 1 コマンドにするため事前に作成）。

事前登録した合格線（走らせる前に確定・§102 系）:
    ★型の比率が**オフライン集計（壁 65% / 挟まれ 11% / 不明 24%）に近づくこと**。
    分類器 v1 は中心線のディスクで壁を測っていたため壁型が 21% しか出なかった。
    4 隅（ヨー込み・`corner_wall_dist`）に直した v2 で 65% 側へ寄れば分類器は妥当。
    **寄らなければ「隅」は原因ではない**ので、分類の設計そのものをやり直す（比率合わせに走らない）。

★**数える母集団は「エピソードの初回（streak=0）」**（09-10 07:35 に判定前へ確定）。
    オフライン集計の 37 回は **0.84 発火/台/レース**＝エピソード単位だった。一方この計器は
    **同一エピソード内の再発（streak>=1）も 1 行ずつ出す**ので 2.2 発火/台/レース になり、
    生の比率をそのまま比べると**別の母集団どうしを比べる**ことになる（実測: 初回だけなら
    壁 41.7%・全件なら 26.9%）。合格線そのものは変えず、**比べる対象をそろえた**。

⚠️ ログには **`型=` が 2 種類**ある。混ぜると意味の違う計器を足し合わせることになる:
      mppi_controller  "Escape started (dir=REV, streak=0) 型=wall ..."   ← ★これが分類器
      bt_navigator     "🔁 同じ場所で再発（3.8秒ぶり）… 型=1(逆向き)"      ← 脱出の変化サイクル（別物）
   なので `Escape started` を含む行だけを読む。

使い方:
    python3 wedge_kind_tally.py output/duel4_wedge2.manifest
    python3 wedge_kind_tally.py output/20260910-*/          # ディレクトリ直指定でも可
"""
import collections
import glob
import os
import re
import sys

# オフライン集計（12 レース 37 回・§102.16）＝合格線の比較対象
BASELINE = {"wall": 0.65, "pinched": 0.11, "unknown": 0.24, "intent": 0.00}

LINE = re.compile(
    r"Escape started \(dir=(?P<dir>FWD|REV), streak=(?P<streak>\d+)\)"
    r"(?:\s+型=(?P<kind>[a-z_]+)"
    r"(?:\s+cap=(?P<cap>[0-9.]+|inf))?"
    r"(?:\s+壁=(?P<wall>[0-9.]+)m|\s+壁=\?)?"
    r"(?:\s+他車=(?P<near>[0-9.]+)m)?"
    r"(?:\s+後方=(?P<behind>[0-9.]+)m|\s+後方=なし)?)?")


def run_dirs(args):
    out = []
    for a in args:
        if os.path.isdir(a):
            out.append(a)
        elif a.endswith(".manifest"):
            base = os.path.dirname(os.path.abspath(a))
            for line in open(a):
                f = line.split("\t")
                if len(f) > 1 and re.match(r"^\d{8}-\d{6}$", f[1].strip()):
                    d = os.path.join(base, f[1].strip())
                    if os.path.isdir(d):
                        out.append(d)
        else:
            out.extend(sorted(glob.glob(a)))
    return out


def main(args):
    dirs = run_dirs(args)
    kinds = collections.Counter()          # ★初回のみ（合格線の母集団）
    kinds_all = collections.Counter()      # 参考: 再発も含めた全件
    per_car = collections.Counter()
    car_races = set()
    rows = []
    fail = 0
    for d in dirs:
        for log in sorted(glob.glob(os.path.join(d, "d*", "autoware.log"))):
            car = os.path.basename(os.path.dirname(log))
            seen = False
            for line in open(log, errors="ignore"):
                if "Escape started" not in line:
                    continue          # ★bt_navigator の 型=N(…) を弾く
                m = LINE.search(line)
                if not m:
                    continue
                k = m.group("kind")
                if k is None:
                    fail += 1          # 分類器 OFF の走行（v1 以前の腕）
                    continue
                kinds_all[k] += 1
                if int(m.group("streak")) == 0:      # ★エピソードの初回だけ数える
                    kinds[k] += 1
                seen = True
                rows.append((os.path.basename(d), car, k, m.group("dir"),
                             int(m.group("streak")), m.group("cap"),
                             m.group("wall"), m.group("near"), m.group("behind")))
            car_races.add(os.path.basename(d) + "/" + car)
            if seen:
                per_car[os.path.basename(d) + "/" + car] += 1

    n = sum(kinds.values())
    n_all = sum(kinds_all.values())
    ncr = max(len(car_races), 1)
    print(f"走行ディレクトリ {len(dirs)} 本 / 台×レース {len(car_races)}")
    print(f"★初回（streak=0・合格線の母集団） {n} 回 = {n/ncr:.2f} 発火/台/レース"
          f"   （オフライン集計は 0.84）")
    print(f"  参考: 再発も含めた全件 {n_all} 回 = {n_all/ncr:.2f} 発火/台/レース"
          f"   / 型なし（分類器 OFF）{fail} 回")
    if n == 0:
        print("★型が 1 つも出ていない。WEDGE_CLASSIFY が届いていない可能性"
              "（env → compose → launch → ノードの順に実パラメータを見ること）")
        return
    print(f"\n{'型':10s} {'回数':>6s} {'比率':>7s}   {'合格線(オフライン)':>18s}  差")
    for k in ("wall", "pinched", "intent", "unknown"):
        c = kinds.get(k, 0)
        r = c / n
        b = BASELINE.get(k)
        d = f"{r - b:+.1%}" if b is not None else "—"
        print(f"{k:10s} {c:6d} {r:7.1%}   {b:18.0%}  {d}")
    for k in sorted(set(kinds) - set(BASELINE)):
        print(f"{k:10s} {kinds[k]:6d} {kinds[k]/n:7.1%}   {'—':>18s}")

    print("\n--- 判定")
    wall = kinds.get("wall", 0) / n
    print(f"  壁型 {wall:.1%}（v1 は 21%・オフライン集計は 65%）")
    if wall >= 0.50:
        print("  ⇒ ★65% 側へ寄った＝**隅で測る修正は正しい**。型ごとの処置へ進める")
    elif wall <= 0.30:
        print("  ⇒ ★寄らなかった＝**「隅」は原因ではない**。分類の設計をやり直す")
        print("     （比率を合わせに閾値をいじらない。合格線に事前登録したとおり）")
    else:
        print("  ⇒ 中間。**この本数では判定できない**として保留する")

    print("\n--- 参考: 再発も含めた全件の比率（合格線には使わない）")
    for k in ("wall", "pinched", "intent", "unknown"):
        c = kinds_all.get(k, 0)
        print(f"  {k:10s} {c:6d} {c/max(n_all,1):7.1%}")

    print("\n--- 型ごとの内訳（cap / 壁 / 他車 / 後方 の中央値・全件）")
    import statistics as st
    by = collections.defaultdict(lambda: collections.defaultdict(list))
    for _, _, k, _, _, cap, wallm, near, behind in rows:
        for name, v in (("cap", cap), ("壁", wallm), ("他車", near), ("後方", behind)):
            if v not in (None, "inf"):
                by[k][name].append(float(v))
    for k in sorted(by):
        parts = " ".join(f"{nm}={st.median(v):.2f}(n={len(v)})"
                         for nm, v in by[k].items() if v)
        print(f"  {k:10s} {parts}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
