#!/usr/bin/env python3
"""「遭遇」単位で追い越しを採点する。レース1本を1標本にしないための道具。

なぜ要るのか
------------
2台ハーネスの A/B は **レース単位の指標（周回・v<0.5・総秒数）では判定できない**。
同一設定の基準を2本取ると、検知 2 vs 6・諦め 3 vs 10・実車速中央 6.81 vs 1.39 と
ばらつく（memory: two_car_harness_variance_invalidates_n1）。原因は
memory: variance_is_the_parked_rival_not_noise のとおり **二値**で、
「一度捕まったかどうか」がレース全体を支配するため。n=1 同士の比較は無意味で、
効果量を見るには各アームで何本も回すしかない — レース単位で数えている限りは。

しかしレース1本には前車との遭遇が10〜20回ある。MPPI が実際に運転しているのも
その区間だけ（稼働率19.8%、追越11.4/緊急7.6/余韻0.7）。**遭遇を標本にすれば
1本から10〜20標本が取れる**ので、同じ走行本数で桁違いに解像度が上がる。

⚠️ 遭遇どうしは独立ではない（1回抜き損ねると以降の交通が変わる）。擬似反復として
   扱うこと。それでも「レース1本=1標本」よりは圧倒的にマシ、という位置づけ。

遭遇の定義（全部 bag だけから決まる。BTのログや内部状態には依存しない＝両アームで同一）
------------------------------------------------------------------------------
開始: 相手がライン弧長で自車の前方 0 < Δs <= START_M[m] に入り、かつ横方向に
      LANE_M[m] 以内（＝同じ走路に居る）。
終了: PASS  … Δs <= -REAR_M（自車が REAR_M 以上前に出た）→ 成功。所要時間を記録
      GONE  … Δs > GONE_M（相手が離れていった＝こちらの問題ではない）
      TIMEOUT … TMAX 秒たっても決着しない → 失敗

使い方:
    # 1本を見る
    python3 aichallenge/utils/encounter_report.py output/20260812-101500
    # A/B（各3本以上）
    python3 aichallenge/utils/encounter_report.py --ab \\
        base output/A1 output/A2 output/A3 vs mppi output/B1 output/B2 output/B3
"""
import argparse
import glob
import math
import os
import statistics
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import course_map  # noqa: E402

START_M = 15.0    # [m] この距離まで近づいたら遭遇開始（相手の ttc_pass_trigger_distance と同等）
LANE_M = 2.5      # [m] 横方向にこれ以内なら「同じ走路」
REAR_M = 3.0      # [m] これだけ前に出たら追い越し成立
GONE_M = 25.0     # [m] 相手がこれだけ離れたら遭遇終了（抜かれた/相手が速い）
TMAX = 90.0       # [s] これを超えたら失敗として打ち切る
MIN_SEC = 1.0     # [s] これ未満の遭遇は数えない（すれ違いのノイズ）
RIVAL_MOVE_MPS = 1.0   # [m/s] 相手が「走り出した」とみなす速度


def load_bag(path):
    """(t, x, y, v) の自車列と、{id: [(t,x,y)]} の他車列を返す。"""
    from mcap_ros2.reader import read_ros2_messages
    ego, others = [], {}
    for m in read_ros2_messages(
            path, topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
        t = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose.position
            ego.append((t, p.x, p.y, m.ros_msg.twist.twist.linear.x))
        else:
            for v in m.ros_msg.vehicles:
                others.setdefault(v.vehicle_id, []).append((t, v.position.x, v.position.y))
    ego.sort()
    for k in others:
        others[k].sort()
    return ego, others


class Frenet:
    """レースライン上の弧長 s と符号つき横位置を出す。"""

    def __init__(self):
        s, x, y, k, *_ = course_map.load_line()
        self.S, self.X, self.Y = s, x, y
        self.L = float(s[-1])
        self.PSI = np.arctan2(np.gradient(y), np.gradient(x))

    def project(self, px, py):
        i = int(np.argmin(np.hypot(self.X - px, self.Y - py)))
        nx, ny = -math.sin(self.PSI[i]), math.cos(self.PSI[i])
        return float(self.S[i]), (px - self.X[i]) * nx + (py - self.Y[i]) * ny

    def ahead(self, s_ego, s_other):
        """相手が自車の何m前か。周回をまたぐので ±L/2 に畳む。"""
        d = (s_other - s_ego) % self.L
        return d - self.L if d > self.L / 2 else d


def rival_start_time(others, t0):
    """全相手が走り出した時刻[s]（相対）。それ以前の遭遇は捨てる。

    【ローカルハーネスの人工物・2026-08-12】自車は /awsim/state == Grounded で発進するが、
    RIVAL_SIMPLE の Pure Pursuit 側は **Start を待つ**。実測(run 20260812-100422)では
        d2: t= 0.0 start condition met: Grounded
            t=29.7 レース開始を検知（Start）      ← ここまで動かない
    で、ローカルでは毎回 **自車に約30秒の無人走行**が与えられる（クラウドは相手も t=5 に
    動き出す）。この間の「遭遇」は grid に停まっている車との遭遇であって追い越しではない。
    残すと両アームに同じ偏りが乗るだけでなく、**遭遇の大半がこれになる**ので薄まる。
    ⚠️ クラウドのbagでは相手はすぐ動くので、この関数はほぼ 0 を返す（無害）。
    """
    latest = 0.0
    for pts in others.values():
        moved = None
        for a, b in zip(pts[::5], pts[5::5]):
            dt = b[0] - a[0]
            if dt <= 0:
                continue
            if math.hypot(b[1] - a[1], b[2] - a[2]) / dt > RIVAL_MOVE_MPS:
                moved = a[0] - t0
                break
        if moved is not None:
            latest = max(latest, moved)
    return latest


def encounters(ego, others, fr, skip_until=0.0):
    """遭遇のリストを返す。skip_until より前に始まった遭遇は捨てる。"""
    t0 = ego[0][0]
    # 自車の (t, s, off, v)
    E = [(t - t0,) + fr.project(x, y) + (abs(v),) for t, x, y, v in ego]
    out = []
    for rid, pts in others.items():
        R = [(t - t0,) + fr.project(x, y) for t, x, y in pts]
        if len(R) < 10:
            continue
        rt = np.array([r[0] for r in R])
        cur = None
        for te, se, offe, ve in E:
            j = int(np.searchsorted(rt, te))
            j = min(max(j, 0), len(R) - 1)
            _, sr, offr = R[j]
            gap = fr.ahead(se, sr)
            lat = abs(offr - offe)
            if cur is None:
                if te >= skip_until and 0.0 < gap <= START_M and lat <= LANE_M:
                    cur = dict(rid=rid, t0=te, s0=se, gaps=[gap], vs=[(te, ve)],
                               offs=[offe], min_gap=gap, end=None)
            else:
                cur['gaps'].append(gap)
                cur['vs'].append((te, ve))
                cur['offs'].append(offe)
                cur['min_gap'] = min(cur['min_gap'], gap)
                if gap <= -REAR_M:
                    cur['end'] = ('PASS', te)
                elif gap > GONE_M:
                    cur['end'] = ('GONE', te)
                elif te - cur['t0'] > TMAX:
                    cur['end'] = ('TIMEOUT', te)
                if cur['end']:
                    if cur['end'][1] - cur['t0'] >= MIN_SEC:
                        out.append(cur)
                    cur = None
        if cur is not None and E[-1][0] - cur['t0'] >= MIN_SEC:
            cur['end'] = ('TIMEOUT', E[-1][0])
            out.append(cur)
    out.sort(key=lambda e: e['t0'])
    return out


def slow_sec(e):
    """遭遇中に v<1.0 だった秒数（＝止まっていた時間）。"""
    s = 0.0
    for (ta, va), (tb, _) in zip(e['vs'], e['vs'][1:]):
        if va < 1.0 and 0 < tb - ta < 1.0:
            s += tb - ta
    return s


STALL_SEC = 2.0   # [s] 遭遇中にこれだけ止まっていたら「自分の失敗」

# ---------------------------------------------------------------------------
# 【コミット窓・2026-08-13】追い越し区間だけに絞った指標
#
# 構成の前提は「通常走行は MPC / 復帰はルールベースの独自ノード / MPPI は追い越しの
# ときだけ」。ところが上の遭遇窓は **相手に 15m 以内へ近づいた瞬間**から始まるので、
# MPC が普通に追走しているだけの時間が大量に混ざる。実際 mppi_controller の稼働率は
# 数%〜10%程度（[追越/緊急/余韻] の実測で 追越 2.1〜8.3%）で、遭遇窓の大半は
# **評価したい制御器が握っていない時間**になる。
#
# そこで遭遇の中から「実際に横へ出て仕掛けている区間」だけを切り出す。
# ⚠️ 窓は **両アームで同一に計算できなければならない**。base 側には MPPI の
#    engage 信号が存在しないので、`/control/mppi_engaged` では窓を切れない
#    （切ると base の窓が空になり比較が成立しない）。自車の横変位で定義する。
#    閾値は戦術層の engage_min_offset と同じ 0.5m。
COMMIT_OFF = 0.5     # [m] これ以上線から出ていたら「仕掛けている」
COMMIT_DROP = 0.7    # [s] 閾値を下回ってこれだけ続いたらコミット終了


def commit_window(e):
    """遭遇の中の「仕掛けている区間」の添字 [i0, i1] を返す。無ければ None。

    gaps / vs / offs は同じ添字で揃っている（encounters() で同時に append）。
    """
    offs, vs = e['offs'], e['vs']
    i0 = next((i for i, o in enumerate(offs) if abs(o) >= COMMIT_OFF), None)
    if i0 is None:
        return None
    i1, below_since = len(offs) - 1, None
    for i in range(i0, len(offs)):
        if abs(offs[i]) >= COMMIT_OFF:
            below_since = None
            continue
        if below_since is None:
            below_since = vs[i][0]
        elif vs[i][0] - below_since >= COMMIT_DROP:
            i1 = i
            break
    return (i0, i1)


def commit_stats(e):
    """コミット窓の中だけで測る。窓が無い遭遇は None（＝一度も仕掛けなかった）。"""
    w = commit_window(e)
    if w is None:
        return None
    i0, i1 = w
    ts = [t for t, _ in e['vs'][i0:i1 + 1]]
    vv = [v for _, v in e['vs'][i0:i1 + 1]]
    gg = e['gaps'][i0:i1 + 1]
    oo = e['offs'][i0:i1 + 1]
    if len(ts) < 2:
        return None
    dur = ts[-1] - ts[0]
    stopped = 0.0
    for (ta, va), (tb, _) in zip(e['vs'][i0:i1 + 1], e['vs'][i0 + 1:i1 + 2]):
        if va < 1.0 and 0 < tb - ta < 1.0:
            stopped += tb - ta
    return dict(
        sec=dur,
        # 仕掛けている間の速度。勝っているチームの署名は「近いのに速い」
        # （[[gap_is_chasing_speed_not_pace]] 追走中 7.2-8.2m/s）。
        v_med=statistics.median(vv),
        # 仕掛けている間に車間をどれだけ詰めたか[m/s]。負なら離されている。
        closing=(gg[0] - gg[-1]) / dur if dur > 0 else 0.0,
        max_off=max(abs(o) for o in oo),
        stopped=stopped,
    )


def verdict(e):
    """遭遇の判定。**「相手が離れた」を無条件に対象外にしてはいけない。**

    【2026-08-12 実データで発見】素朴に PASS/GONE/TIMEOUT で数えると、race97 の
        t= 99.5 T7で緊急停止 12秒 → 相手が逃げる → GONE
        t=140.9 継ぎ目で壁に接触   → 相手が逃げる → GONE
    がどちらも「こちらの問題ではない」に落ちて**成功率の分母から消えた**。
    止まって置いていかれるのは MPPI が防ぐべき事象そのものなので、これを対象外に
    すると**直したい失敗だけが見えない指標**になる。

    そこで gap が開いた理由を自車の挙動で切り分ける:
      ✅PASS  … REAR_M 以上前に出た
      ❌LOST  … 決着せず、かつ遭遇中に STALL_SEC 以上止まっていた（＝自分が止まった）
      ➖GONE  … 決着せず、止まってもいない（＝相手が単に速い。対象外）
    成功率は PASS / (PASS + LOST) で出す。GONE は分母に入れない。
    """
    kind = e['end'][0]
    if kind == 'PASS':
        return 'PASS'
    return 'LOST' if slow_sec(e) >= STALL_SEC else 'GONE'


def score(encs):
    """遭遇リストを集計値にする。"""
    if not encs:
        return None
    for e in encs:
        e['verdict'] = verdict(e)
    passed = [e for e in encs if e['verdict'] == 'PASS']
    lost = [e for e in encs if e['verdict'] == 'LOST']
    gone = [e for e in encs if e['verdict'] == 'GONE']
    dur = lambda e: e['end'][1] - e['t0']          # noqa: E731
    judged = passed + lost

    # コミット窓（追い越し区間のみ）。判定対象 = PASS + LOST に限る。
    cw = [(e, commit_stats(e)) for e in judged]
    committed = [(e, c) for e, c in cw if c is not None]
    never = [e for e, c in cw if c is None]
    c_pass = [c for e, c in committed if e['verdict'] == 'PASS']

    return dict(
        n=len(encs),
        n_pass=len(passed),
        n_lost=len(lost),
        n_gone=len(gone),
        pass_rate=(100.0 * len(passed) / len(judged)) if judged else float('nan'),
        t_pass=[dur(e) for e in passed],
        t_all=[dur(e) for e in judged],
        stopped=[slow_sec(e) for e in judged],
        max_off=[max(abs(o) for o in e['offs']) for e in judged],
        lost_sec=sum(slow_sec(e) for e in encs),
        # --- 追い越し区間のみ ---
        c_n=len(committed),
        c_never=len(never),
        # 仕掛けた遭遇のうち抜けた割合。分母を「仕掛けた回数」にするので
        # 「そもそも仕掛けなかった」は別枠になる（ゲート不具合はここに出る）。
        c_rate=(100.0 * len(c_pass) / len(committed)) if committed else float('nan'),
        c_sec=[c['sec'] for _, c in committed],
        c_v=[c['v_med'] for _, c in committed],
        c_closing=[c['closing'] for _, c in committed],
        c_off=[c['max_off'] for _, c in committed],
        c_stopped=[c['stopped'] for _, c in committed],
    )


def med(v):
    return statistics.median(v) if v else float('nan')


def bags_of(target):
    """run ディレクトリでも mcap パスでも受ける。"""
    if target.endswith('.mcap'):
        return [target]
    for pat in (f"{target}/d1/rosbag2_autoware/*.mcap", f"{target}/**/*.mcap"):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits
    return []


def collect(targets, fr):
    encs = []
    for tgt in targets:
        bags = bags_of(tgt)
        if not bags:
            print(f"  ⚠️ mcap が無い: {tgt}")
            continue
        for b in bags:
            ego, others = load_bag(b)
            if len(ego) < 100:
                print(f"  ⚠️ 自車の記録が短すぎる: {b}")
                continue
            skip = rival_start_time(others, ego[0][0])
            e = encounters(ego, others, fr, skip)
            note = f"（相手の発進 t={skip:.0f}s まで除外）" if skip > 2.0 else ""
            print(f"  {os.path.basename(os.path.dirname(os.path.dirname(b))) or b}: "
                  f"遭遇 {len(e)}件 {note}")
            encs += e
    return encs


def listing(encs):
    """遭遇を1件ずつ出す。集計値だけでは指標が壊れていても気付けないので必ず監査する。"""
    print(f"\n  {'t0':>6} {'相手':>4} {'s':>6} {'判定':<10}{'長さ':>6}{'停止':>6}"
          f"{'最小gap':>8}{'最大横':>7}")
    for e in encs:
        mark = {'PASS': '✅抜いた', 'LOST': '❌止まった', 'GONE': '➖対象外'}[e['verdict']]
        print(f"  {e['t0']:6.1f} {e['rid']:>4} {e['s0']:6.1f} {mark:<10}"
              f"{e['end'][1] - e['t0']:6.1f}{slow_sec(e):6.1f}{e['min_gap']:8.2f}"
              f"{max(abs(o) for o in e['offs']):7.2f}")


def report(name, encs, show_list=False):
    sc = score(encs)
    print(f"\n===== {name}")
    if sc is None:
        print("  遭遇 0件 — 相手に追いついていない。ハーネスの RIVAL_VMAX を見直すこと")
        return
    if show_list:
        listing(encs)
    print(f"  遭遇 {sc['n']}件 = ✅{sc['n_pass']} ❌{sc['n_lost']} ➖{sc['n_gone']}(対象外)"
          f"   **成功率 {sc['pass_rate']:.0f}%**  (分母 {sc['n_pass'] + sc['n_lost']})")
    print(f"  抜くまでの時間   中央 {med(sc['t_pass']):6.1f}s  "
          f"(成功{len(sc['t_pass'])}件: {', '.join('%.0f' % t for t in sorted(sc['t_pass'])[:12])})")
    print(f"  遭遇の長さ       中央 {med(sc['t_all']):6.1f}s")
    print(f"  遭遇中に止まった 中央 {med(sc['stopped']):6.1f}s  全遭遇の合計 {sc['lost_sec']:.0f}s")
    print(f"  出せた横位置     中央 {med(sc['max_off']):6.2f}m")
    print(f"  --- 追い越し区間のみ（|横|>={COMMIT_OFF}m の間）---")
    print(f"  仕掛けた {sc['c_n']}件 / 仕掛けなかった {sc['c_never']}件"
          f"   **仕掛けた中の成功率 {sc['c_rate']:.0f}%**")
    print(f"  区間の長さ       中央 {med(sc['c_sec']):6.1f}s")
    print(f"  区間中の速度     中央 {med(sc['c_v']):6.2f}m/s   "
          f"(上位チームは追走中 7.2-8.2)")
    print(f"  区間中の詰め     中央 {med(sc['c_closing']):+6.2f}m/s  (負なら離されている)")
    print(f"  区間中の停止     中央 {med(sc['c_stopped']):6.1f}s")
    print(f"  区間中の横位置   中央 {med(sc['c_off']):6.2f}m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('targets', nargs='*', help='run ディレクトリ か *.mcap')
    ap.add_argument('--ab', action='store_true',
                    help='「名前 対象... -- 名前 対象...」の形で2群を比較する')
    ap.add_argument('--list', action='store_true', dest='show_list',
                    help='遭遇を1件ずつ出す（指標の監査用。集計値だけを信用しないこと）')
    a = ap.parse_args()
    fr = Frenet()

    if not a.ab:
        if not a.targets:
            ap.error('対象を1つ以上指定すること')
        print('読み込み:')
        report('全体', collect(a.targets, fr), a.show_list)
        return

    # 区切りは 'vs'。**'--' は使えない** — argparse が最初の '--' を自分で食うので、
    # ここへ渡る前に消えて1群になってしまう（2026-08-12 に踏んだ）。互換のため両方受ける。
    groups, cur = [], None
    for tok in a.targets:
        if tok in ('--', 'vs'):
            cur = None
        elif cur is None:
            cur = [tok, []]
            groups.append(cur)
        else:
            cur[1].append(tok)
    if len(groups) != 2:
        ap.error("--ab は「名前 対象... vs 名前 対象...」の2群で指定すること（区切りは vs。-- は argparse が食う）")

    res = []
    for name, targets in groups:
        print(f'読み込み [{name}]:')
        encs = collect(targets, fr)
        res.append((name, encs, score(encs)))
        report(name, encs, a.show_list)

    (na, _, sa), (nb, _, sb) = res
    if sa and sb:
        print(f"\n===== {na} → {nb}")
        print(f"  成功率      {sa['pass_rate']:5.0f}% → {sb['pass_rate']:5.0f}%   "
              f"(✅❌ n={sa['n_pass'] + sa['n_lost']} / {sb['n_pass'] + sb['n_lost']})")
        print(f"  抜くまで中央 {med(sa['t_pass']):5.1f}s → {med(sb['t_pass']):5.1f}s")
        print(f"  遭遇中の停止 {med(sa['stopped']):5.1f}s → {med(sb['stopped']):5.1f}s (中央)")
        print(f"  横位置 中央  {med(sa['max_off']):5.2f}m → {med(sb['max_off']):5.2f}m")
        print(f"\n  --- 追い越し区間のみ ---")
        print(f"  仕掛けた回数 {sa['c_n']:5d}  → {sb['c_n']:5d}   "
              f"(仕掛けなかった {sa['c_never']} / {sb['c_never']})")
        print(f"  仕掛け成功率 {sa['c_rate']:5.0f}% → {sb['c_rate']:5.0f}%")
        print(f"  区間中の速度 {med(sa['c_v']):5.2f}  → {med(sb['c_v']):5.2f} m/s  "
              f"← 勝ち筋はここ（[[gap_is_chasing_speed_not_pace]]）")
        print(f"  区間中の詰め {med(sa['c_closing']):+5.2f}  → {med(sb['c_closing']):+5.2f} m/s")
        print(f"  区間の長さ   {med(sa['c_sec']):5.1f}  → {med(sb['c_sec']):5.1f} s")
        print(f"  区間中の横位置 {med(sa['c_off']):3.2f} → {med(sb['c_off']):3.2f} m")
        print("\n  ⚠️ 遭遇は独立でない（1回抜き損ねると以降の交通が変わる）。"
              "擬似反復として読むこと。\n"
              "  ⚠️ 各アーム3本以上で取ること。1本ずつの比較は "
              "two_car_harness_variance_invalidates_n1 のとおり無効。")


if __name__ == '__main__':
    main()
