#!/usr/bin/env python3
"""脱出・復帰がレースのどれだけを占拠したかを、autoware.log から出す。

なぜ要るのか（2026-08-12 race109 で既存指標が全滅した）
------------------------------------------------------
race109(敗/4.72周) は「どこかで詰まった」形ではなかった。**脱出モードが走行の約半分を
占拠して這っていた**。そのため:

  ・停止の指標（v<0.5 の割合、v<1 が10秒以上の「崩れ」）は **3回43秒しか拾わなかった**。
    脱出が車を小刻みに動かすので「停止」に数えられない。
  ・区間通過の指標（zone_report）も、全周で薄く遅いので特定区間には出ない。
  ・遭遇の指標（encounter_report）は他車との絡みしか見ないが、race109 の遅さは
    **単独時**（前車なしで中央 2.71m/s、勝った race97 は 7.42m/s）に出ていた。

実際の内訳（race109、📤出力の出所別）:

    🔄Overtake        253件  指令6.94 → 実車速 6.44   ← 正常
    ↩️Lane(素通し)     169件  指令9.60 → 実車速 8.04   ← 正常
    🆘Escape(制動)     160件  指令9.60 → 実車速 **1.31**
    ↩️Lane(オフセット)  126件  指令9.60 → 実車速 **0.16**
    🆘Escape           96件  指令2.78 → 実車速 **0.71**
    ↩️Lane(復帰済)      53件  指令9.60 → 実車速 **0.05**

関連: escape_outlives_its_cause / stuck_recovery_node_is_not_viable_yet（復帰が52.7%を占拠）

使い方:
    python3 aichallenge/utils/escape_report.py output/20260812-150639
    python3 aichallenge/utils/escape_report.py --ab base output/A1 A2 vs fix output/B1 B2
"""
import argparse
import glob
import os
import re
import sys

LINE = re.compile(
    r'\[(\d{10}\.\d+)\].*?出所=(\S+?)\s+v_traj=([0-9.]+)→([0-9.]+)m/s'
    r'.*?実車速=(-?[0-9.]+)')
# 「全開を指令しているのに動いていない」の閾値。機構名に依存しない症状の指標。
CMD_FAST = 5.0
ACT_SLOW = 2.0
ESCAPE_KEYS = ('🆘',)          # 脱出そのもの
RECOVER_KEYS = ('↩️Lane(オフセット', '↩️Lane(復帰済')   # 脱出後にラインへ戻る相


def logs_of(target):
    if target.endswith('.log'):
        return [target]
    for pat in (f"{target}/d1/autoware.log", f"{target}/**/autoware.log"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits
    return []


def parse(path):
    """(t, 出所, 指令, 実車速) の列。"""
    out = []
    for line in open(path, errors='replace'):
        m = LINE.search(line)
        if m:
            out.append((float(m.group(1)), m.group(2).rstrip(')'),
                        float(m.group(4)), float(m.group(5))))
    out.sort()
    return out


def summarise(rows):
    """出所ごとの占有時間[s]と実車速。

    📤 はスロットル出力なので、連続する2行の間隔をその区間の時間として按分する。
    ⚠️ 厳密な時間ではない（他の理由で行が飛ぶと過大に見える）ので、**割合**で読むこと。
    """
    per = {}
    total = 0.0
    fast_cmd_slow = 0.0
    for (t0, src, cmd, act), (t1, *_r) in zip(rows, rows[1:]):
        dt = t1 - t0
        if not (0 < dt < 3.0):      # 行が飛んだ区間は捨てる
            continue
        total += dt
        a = per.setdefault(src, [0.0, []])
        a[0] += dt
        a[1].append(abs(act))
        if cmd >= CMD_FAST and abs(act) < ACT_SLOW:
            fast_cmd_slow += dt
    return per, total, fast_cmd_slow


def med(v):
    v = sorted(v)
    return v[len(v) // 2] if v else float('nan')


def report(name, files, show=True):
    per_all, tot_all, fcs_all = {}, 0.0, 0.0
    for f in files:
        rows = parse(f)
        if len(rows) < 20:
            print(f"  ⚠️ 📤出力が少なすぎる: {f}")
            continue
        per, tot, fcs = summarise(rows)
        tot_all += tot
        fcs_all += fcs
        for k, (d, sp) in per.items():
            a = per_all.setdefault(k, [0.0, []])
            a[0] += d
            a[1] += sp
        if show:
            esc = sum(d for k, (d, _s) in per.items()
                      if any(x in k for x in ESCAPE_KEYS + RECOVER_KEYS))
            print(f"  {os.path.basename(os.path.dirname(os.path.dirname(f)))}: "
                  f"脱出+復帰 {100 * esc / tot:4.1f}%  全開なのに遅い {100 * fcs / tot:4.1f}%")
    if not tot_all:
        return None
    esc = sum(d for k, (d, _s) in per_all.items() if any(x in k for x in ESCAPE_KEYS))
    rec = sum(d for k, (d, _s) in per_all.items() if any(x in k for x in RECOVER_KEYS))
    print(f"\n===== {name}")
    print(f"{'出所':<22}{'占有':>7}{'実車速中央':>11}")
    for k, (d, sp) in sorted(per_all.items(), key=lambda kv: -kv[1][0]):
        if d / tot_all < 0.01:
            continue
        print(f"{k:<22}{100 * d / tot_all:6.1f}%{med(sp):11.2f}")
    print(f"  **🆘脱出の占拠率 {100 * esc / tot_all:.1f}%**"
          f"   ↩️復帰の占拠率 {100 * rec / tot_all:.1f}%"
          f"   合計 {100 * (esc + rec) / tot_all:.1f}%")
    print(f"  **全開({CMD_FAST}以上)を指令して実車速<{ACT_SLOW} だった割合 "
          f"{100 * fcs_all / tot_all:.1f}%**")
    return dict(esc=100 * esc / tot_all, rec=100 * rec / tot_all,
                fcs=100 * fcs_all / tot_all)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ab', action='store_true', help='「名前 対象... vs 名前 対象...」')
    ap.add_argument('targets', nargs='+')
    a = ap.parse_args()
    if not a.ab:
        files = [f for t in a.targets for f in logs_of(t)]
        report('全体', files)
        return
    groups, cur = [], None
    for tok in a.targets:
        if tok in ('vs', '--'):
            cur = None
        elif cur is None:
            cur = [tok, []]
            groups.append(cur)
        else:
            cur[1].append(tok)
    res = []
    for nm, tg in groups:
        print(f'読み込み [{nm}]:')
        res.append((nm, report(nm, [f for t in tg for f in logs_of(t)])))
    if len(res) == 2 and all(r[1] for r in res):
        (na, x), (nb, y) = res
        print(f"\n===== {na} → {nb}")
        print(f"  🆘脱出の占拠率   {x['esc']:5.1f}% → {y['esc']:5.1f}%")
        print(f"  ↩️復帰の占拠率   {x['rec']:5.1f}% → {y['rec']:5.1f}%")
        print(f"  全開なのに遅い   {x['fcs']:5.1f}% → {y['fcs']:5.1f}%")


if __name__ == '__main__':
    main()
