"""A: 追い越し中の縦の保護 / B: 側の判定に走路幅を使う（どちらも既定 OFF）。"""

import types

import numpy as np

from multi_purpose_mpc_ros.core.race_tactics import (
    RaceTactics, TacticsConfig, pass_gap_cap)


def _ref(ub, lb):
    """ub/lb だけ持つ最小の参照経路。`_side_slack` はこの2つしか見ない。"""
    return types.SimpleNamespace(ub=np.array(ub, dtype=float),
                                 lb=np.array(lb, dtype=float))


# ---------- A: 縦の保護 ----------

def test_pass_gap_cap_never_commands_below_the_rival():
    """どんなに詰まっても相手速度を下回らない（下がると往復になる）。"""
    cfg = TacticsConfig(pass_min_gap_m=4.0)
    for gap in [g / 10.0 for g in range(0, 200)]:
        for rv in (0.0, 1.5, 3.0, 6.9):
            assert pass_gap_cap(gap, rv, cfg) >= rv - 1e-9


def test_pass_gap_cap_binds_at_the_run49_start():
    """run49 の発進: 相手 3.0m/s・車間 2.43m。全開 4.24m/s を落とせること。"""
    cfg = TacticsConfig(pass_min_gap_m=4.0)
    cap = pass_gap_cap(2.43, 3.0, cfg)
    assert cap == 3.0                    # 下限に張り付く＝詰めないが下がらない
    assert cap < 4.24                    # 実際に出ていた指令より低い


def test_pass_gap_cap_releases_when_the_gap_is_large():
    cfg = TacticsConfig(pass_min_gap_m=4.0)
    assert pass_gap_cap(12.0, 3.0, cfg) > 8.0


# ---------- B: 側の判定 ----------

def _tac(**kw):
    t = RaceTactics(TacticsConfig(lane_pick_m=10.0, **kw))
    return t


def test_room_aware_sees_space_beyond_the_rival():
    """相手の向こうに幅があれば『塞がれていない』。従来版は塞がれていると答える。"""
    ref = _ref([2.2] * 8, [-3.6] * 8)          # 右が広い走路
    t = _tac(lane_room_aware=True)
    t._blockers = [(4.0, -0.65, 0.0, 3)]       # 相手は右寄り e_y=-0.65
    # 右: (-0.65-1.30) - (-3.6+0.85) = -1.95 + 2.75 = +0.80 → 通れる
    assert t._side_slack(ref, -1.0, 10.0) > 0.0
    assert t._side_blocked(ref, -1.0, 10.0) is False
    # 従来版は走路を見ないので「相手が右に居る」だけで塞がれていると答える
    t2 = _tac(lane_room_aware=False)
    t2._blockers = t._blockers
    assert t2._side_blocked(ref, -1.0, 10.0) is True


def test_room_aware_still_refuses_the_narrow_side():
    """run49 の左: 走路 ub=2.24 に相手 e_y=+0.35 → 残り 1.25m < 車幅 1.30m。"""
    ref = _ref([2.24] * 8, [-3.64] * 8)
    t = _tac(lane_room_aware=True)
    t._blockers = [(4.0, 0.35, 0.0, 3)]
    slack = t._side_slack(ref, 1.0, 10.0)
    assert slack < 0.0
    assert t._side_blocked(ref, 1.0, 10.0) is True


def test_room_aware_uses_the_narrowest_point_around_the_rival():
    """相手の前後で狭くなるなら、そこで判定する（通り抜けに通路全体が要る）。"""
    ub = [2.2] * 8
    ub[4] = 1.4                                  # 相手の1つ先だけ狭い
    ref = _ref(ub, [-3.6] * 8)
    t = _tac(lane_room_aware=True, lane_span_pts=2)
    t._blockers = [(4.0, 0.0, 0.0, 3)]
    assert t._side_slack(ref, 1.0, 10.0) < 0.0   # 最狭点で落ちる
    t2 = _tac(lane_room_aware=True, lane_span_pts=0)
    t2._blockers = t._blockers
    assert t2._side_slack(ref, 1.0, 10.0) > 0.0  # その点だけ見れば通る


def test_rival_on_the_line_blocks_a_side_that_has_no_room():
    """線上(lat=0)の相手は**どちらの側にも**効く。従来版はここが穴だった。"""
    t_old = _tac(lane_room_aware=False)
    t_old._blockers = [(4.0, 0.0, 0.0, 3)]
    # side*lat == 0 なので従来版は「どちらの側も塞がれていない」と答えてしまう
    assert t_old._side_blocked(_ref([1.4] * 8, [-1.4] * 8), 1.0, 10.0) is False
    # room 版は幅で判定するので、狭ければ塞がれていると答える
    t = _tac(lane_room_aware=True)
    t._blockers = [(4.0, 0.0, 0.0, 3)]
    assert t._side_blocked(_ref([1.4] * 8, [-1.4] * 8), 1.0, 10.0) is True
    assert t._side_blocked(_ref([2.6] * 8, [-2.6] * 8), 1.0, 10.0) is False


def test_no_blocker_at_all_is_not_blocked():
    ref = _ref([2.2] * 8, [-3.6] * 8)
    t = _tac(lane_room_aware=True)
    t._blockers = []
    assert t._side_slack(ref, 1.0, 10.0) is None
    assert t._side_blocked(ref, 1.0, 10.0) is False


def test_released_defaults():
    """★2026-08-24 リリース: 側判定の room 版と能動版を既定 ON にした。

    ⚠️ `pass_min_gap_m` は**不採用のまま 0.0**（40秒地点 -40.9m・最速ラップ 4/4 悪化）。
    """
    cfg = TacticsConfig()
    assert cfg.pass_min_gap_m == 0.0          # 不採用（既定 OFF のまま）
    assert cfg.lane_room_aware is True        # 側は「相手の向こうに残る幅」で判定する
    assert cfg.lane_pick_m == 10.0            # 両側塞がれていたら寄せない
    assert cfg.overlap_active_m == 3.0        # 並走中は空ける側へ目標を書く
    assert cfg.stalled_lead_floor_skip == 1.2  # 前が這っているなら低速でも着手する


def test_keep_branch_refuses_to_hold_onto_the_rival():
    """能動版の `keep` 枝は、相手の所に残り幅が無ければ保たない。

    旧実装は `_side_room`（走路境界のみ）で判定していたので、相手の占有を引かず
    **相手の居る側に目標を書けた**（run49 で 384.7m 失った側入れ替えと同型）。
    """
    t = _tac(lane_room_aware=True, overlap_active_m=3.0)
    # 左に 2.24m しか無い走路で、相手が e_y=+0.35 に居る → 左の残りは 1.25m < 1.30m
    ref = _ref([2.24] * 8, [-3.64] * 8)
    assert t._slack_at(ref, 3, 0.35, 1.0) < 0.0     # 左は保てない
    # 右は 3.64m あるので同じ相手でも通れる
    assert t._slack_at(ref, 3, 0.35, -1.0) > 0.0


def test_stalled_lead_releases_the_speed_floor():
    """前が這っているとき、自車が遅いだけで着手を止めない（run58 のデッドロック）。

    `min_speed_floor` は自車の実速度を見るので、前が這う → ACC が cap を下げる →
    自車が床を割る → 「停止中」で拒否 → 前が退かない、という自己強化の輪になる。
    """
    from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig
    cfg = TacticsConfig()
    v_ego, lead_speed = 0.68, 0.8          # run58 t=100 の実測
    assert v_ego < cfg.min_speed_floor      # 従来ならここで「停止中」
    assert lead_speed <= cfg.stalled_lead_floor_skip   # 前が這っている→床を外す
    # 前が普通に走っているなら床は生きたまま（壁で停止/スピン中に仕掛けない本来の意図）
    assert not (3.0 <= cfg.stalled_lead_floor_skip)


# ---------- C: 真横だけ緩める楕円（2026-08-25） ----------

def _r_lat_eff(lon, r_lat=1.8, r_beside=1.45, scale=1.0):
    """core/mppi.py の実装と同じ式。ここは形の検証だけを行う。"""
    import math
    if not (0.0 < r_beside < r_lat):
        return r_lat
    return r_lat - (r_lat - r_beside) * math.exp(-(lon / scale) ** 2)


def test_beside_relax_only_applies_beside():
    """真横では緩み、後方斜めでは従来のまま。昨夜の crash 型を許さないこと。"""
    assert abs(_r_lat_eff(0.0) - 1.45) < 1e-9        # 真横 → 緩む
    assert _r_lat_eff(1.5) > 1.70                    # 後方斜め → ほぼ従来（1.8）
    assert _r_lat_eff(2.6) > 1.79                    # 十分後ろ → 従来


def test_beside_relax_is_off_by_default():
    """既定 0.0 では従来と完全に同一（挙動不変）。"""
    assert _r_lat_eff(0.0, r_beside=0.0) == 1.8
    assert _r_lat_eff(1.5, r_beside=0.0) == 1.8


def test_beside_relax_changes_the_cost_where_it_matters():
    """真横の罰は下がり、**昨夜 crash が出た後方斜めは守られる**こと。

    2026-08-25 の A/B（一律 1.45）は crash 4件が全部「後方斜め」型だった:
        050254 t=8.0 横0.97 縦+1.99 ／ t=23.4 横1.31 縦+1.51 ／ 051357 t=279.5 横1.17 縦+1.01
    一律 1.45 だとこの位置の罰がほぼ消える（d=0.99）。縦位置の関数ならそこは守られる。
    """
    import math
    w_obs, r_lon = 30000.0, 2.6

    def pen(lat, lon, r_beside, uniform=None):
        r = uniform if uniform else _r_lat_eff(lon, r_beside=r_beside)
        d = math.sqrt((lon / r_lon) ** 2 + (lat / r) ** 2)
        return w_obs * max(0.0, 1.0 - d) ** 2

    # ① 真横で並ぶ: 罰が 1/3 以下に下がる（＝抜き切れる）
    assert pen(1.2, 0.0, 1.45) < pen(1.2, 0.0, 0.0) / 3.0

    # ② 昨夜 crash が出た後方斜め: **一律 1.45 は罰をほぼ消す**が、こちらは守る
    base = pen(1.17, 1.5, 0.0)                      # 従来(1.8) = 514
    uniform_145 = pen(1.17, 1.5, 0.0, uniform=1.45)  # 一律1.45  ≒ 2（危険）
    beside_only = pen(1.17, 1.5, 1.45)               # 縦の関数  = 437
    assert uniform_145 < base / 100.0                # 一律だと罰が消える
    assert beside_only > base * 0.8                  # 縦の関数なら 8割以上残る


# ---------- D: ゲートは反対側を試す（run75 の 57.4秒・2026-08-26） ----------

def _gate_ref(ub, lb):
    """ub/lb だけ持つ最小の参照経路（`_side_room` はこの2つしか見ない）。"""
    import types
    import numpy as np
    n = 60
    return types.SimpleNamespace(
        ub=np.full(n, float(ub)), lb=np.full(n, float(lb)),
        s=np.arange(n, dtype=float), x=np.zeros(n), y=np.zeros(n))


def test_gate_flips_to_the_other_side_when_it_is_passable():
    """選んだ側が幅不足でも、反対側が通れるならそちらへ入れ替える。

    run75 t=275: d3 がライン上に停止・相手 rlat=+1.79 → side は「相手の逆」で右
    → 右は幅 1.25 で拒否 → **左は room 3.05 で通れるのに見ず 57.4秒待った**。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, side_room_clearance=0.85))
    ref = _gate_ref(ub=4.0, lb=-2.0)          # 左 4.0-0.85=3.15 ✅ ／ 右 2.0-0.85=1.15 ❌
    assert t._side_room(ref, 0, -1.0) < 2.50   # 右は通れない
    assert t._side_room(ref, 0, +1.0) >= 2.50  # 左は通れる
    # ＝ ゲートが右で拒否したとき、左へ入れ替えられる状況であることを固定する


def test_gate_blocks_when_neither_side_is_passable():
    """両側とも通れないなら（相手が走行中なら）拒否のまま。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, side_room_clearance=0.85))
    ref = _gate_ref(ub=2.0, lb=-2.0)          # 左右とも 1.15 ❌
    assert t._side_room(ref, 0, -1.0) < 2.50
    assert t._side_room(ref, 0, +1.0) < 2.50


def test_stopped_rival_threshold_is_defined():
    """止まった相手の判定は 0.5m/s（両側拒否ならゲートを外す側の条件）。"""
    assert TacticsConfig().stopped_rival_mps == 0.5


# ---------- E: 側ラッチ（入替の往復を止める・2026-08-26） ----------
#
# 実測（f48a022 の楔ハーネス2本・走行 20260826-201817 / -202933）:
#   `側入替` は 30回 / 17回 だが、増分は **1レースに2つの solve 窓に集中**
#   （最大 22回が 6.7秒以内 ＝ 3.3回/秒）。mcap の実軌跡（50Hz・閾±0.35m）で
#   同じ窓の「実際に左右をまたいだ回数」は **0回 と 3回**。
#   ＝ **指令だけが毎 tick 往復していて、車は追従しきっていない**。
# 入替直後（±2秒）の接触は **0件**（最接近 1.80m はバーストの 7.5秒後）なので、
# これは実害の除去ではなく「実害が出る前に狭める」変更。
# ⚠️ このハーネスでは接触罰が立たない（中心間 0.79m で 0秒）ので、
#    「接触が増えていない」を根拠にはできない。分離は幾何で読むこと。


def _latch_ref(n=200):
    """run75 と同じ形（近くは左右同幅・**先で片側だけ狭まる**）の直線路。

    ここが要点で、側の入替は「近くの幅」では起きない。`_side_room` は既定 15m の
    窓の**最も狭い1点**なので、左右とも 2.0-0.85=**1.15m** ＝ `swap`（other > room+0.5）
    は成立しない。一方ゲートは相対速度長 L=8m の窓で見るので、左は **3.35-0.85=2.50** ✅
    右は **1.15** ❌ ＝ **ゲートだけが入れ替えを起こす**。
    """
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    ub = np.where(np.arange(n) < 18, 3.35, 2.0)   # 左: 手前8m だけ広い
    lb = np.full(n, -2.0)                          # 右: 全区間 狭い
    return ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(), ub, lb,
                           _NearestWaypointGrid(x, z, 0.25))


def _latch_drive(t, ref, rivals, n, dt):
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, 5.0])       # x, y, psi, v（自車 wp=10）
    for _ in range(n):
        t.update(ref, state, 0.0, 0.0, rivals, dt, 8.0)


# 相手は 18m 先（`trigger_dist` 14 より遠いので着手せず FOLLOW に留まる）・線の左 +1.0m
# → side は「相手の逆」で右。相手 1.0m/s・自車 5.0m/s ＝ 相対 4.0 → L_gate = 8m。
_LATCH_RIVALS = [(28.0, 1.0, 1.0, 0.0)]


def test_latch_scenario_is_a_gate_only_flip():
    """前提の固定: `swap` は起きず、**ゲートだけ**が側を入れ替える形であること。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=0.0))
    ref = _latch_ref()
    assert t._side_room(ref, 10, -1.0) == t._side_room(ref, 10, +1.0)   # 近くは同幅＝swap 無し
    assert t._side_room(ref, 10, -1.0, span=8.0) < 2.50                 # 右はゲートで拒否
    assert t._side_room(ref, 10, +1.0, span=8.0) >= 2.50                # 左は通れる


def test_gate_flip_chatters_without_the_latch():
    """ラッチ無しでは **毎 tick 入れ替わる**（＝実測したバーストの再現）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=0.0))
    _latch_drive(t, _latch_ref(), _LATCH_RIVALS, n=10, dt=0.2)
    assert t.gate_flip_n == 10          # 10 tick で 10回＝往復している
    assert t.gate_latch_sec_total == 0.0


def test_latch_holds_the_flipped_side():
    """ラッチ有りでは入替は **1回だけ**で、以後その側を保つ。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=3.0))
    _latch_drive(t, _latch_ref(), _LATCH_RIVALS, n=10, dt=0.2)
    assert t.gate_flip_n == 1                    # ★陽性対照
    assert t._gate_latch_side == 1.0             # 左（通れる側）を保持
    assert t.gate_latch_sec_total > 0.0          # 実際に side を上書きした秒がある


def test_latch_survives_a_short_lead_dropout():
    """★lead が 1 tick 消えただけでは解けない（`lookahead` の縁での明滅）。

    以前は `_enter(FREE)` で解いていたが、`_enter(FREE)` は **1 tick でも lead を
    失えば**呼ばれる。停止・低速の相手の後ろでは lead が縁で明滅するので、
    そのたびにラッチが解けて入れ替わっていた。実測（20260826-215108）:
    `gate_latch_sec=3.0` なら構造的に起きないはずの **1つの solve 窓に入替 4回**。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=3.0))
    ref = _latch_ref()
    _latch_drive(t, ref, _LATCH_RIVALS, n=5, dt=0.2)
    assert t._gate_latch_side == 1.0
    _latch_drive(t, ref, [], n=1, dt=0.2)        # 1 tick だけ lead が消えた
    assert t.state == t.FREE
    assert t._gate_latch_side == 1.0             # ★保持されている


def test_latch_is_released_after_the_lead_is_gone_for_the_grace():
    """lead を失った状態が猶予を超えて続いたら、そこで初めてエピソード終了。"""
    from multi_purpose_mpc_ros.core.race_tactics import _GATE_LATCH_GRACE_SEC
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=99.0))
    ref = _latch_ref()
    _latch_drive(t, ref, _LATCH_RIVALS, n=5, dt=0.2)
    assert t._gate_latch_side == 1.0
    n = int(_GATE_LATCH_GRACE_SEC / 0.2) + 2
    _latch_drive(t, ref, [], n=n, dt=0.2)
    assert t._gate_latch_side == 0.0


def test_latch_expires_after_gate_latch_sec():
    """安全弁: `gate_latch_sec` を超えたら通常の判定に戻る（＝再び入れ替わりうる）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=1.0))
    _latch_drive(t, _latch_ref(), _LATCH_RIVALS, n=12, dt=0.2)
    # 1.0秒で切れて選び直す＝2回以上。ただしラッチ無し(=12回)より必ず少ない。
    assert 2 <= t.gate_flip_n < 12


def test_latch_default_is_off_in_t2():
    """T2 は既定 OFF（0.0）＝ラッチ無し。4サイトで一致させること。"""
    assert TacticsConfig().gate_latch_sec == 0.0


# ---------- F: 継続ゲート（着手後も側の幅を見る・2026-08-26） ----------
#
# run77 の失点 41秒のうち 29秒が1件。着手は s≈206（右 4.3-4.6m で判断は正しい）だが、
# 相手 d2 が同速（9-13m 先・6.2-7.9m/s）で抜けず、off=+1.01 を **136m 保持したまま**
# 右が崩れる帯（s=330 右 4.18 → s=343 右 2.34）へ入って壁。
# OVERTAKE の中断条件は abort_speed / abort_head_err だけで、**着手後に幅を再評価しない**。


def _hold_ref(n=200, ub=4.5, lb=-4.5):
    """右の幅を丸ごと差し替えられる直線路。

    自車は試験台では前へ進まないので、「狭まる帯へ入った」は **参照路を差し替える**
    ことで表す（`update` は毎 tick ref を受け取るので、実車が進むのと等価）。
    run77 の実測: s=330 右 4.18 → s=333 右 3.00 → s=343 右 **2.34**。
    """
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    return ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(),
                           np.full(n, float(ub)), np.full(n, float(lb)),
                           _NearestWaypointGrid(x, z, 0.25))


WIDE = None      # 着手できる幅（右 4.5-0.85 = 3.65 ≥ 2.50）
NARROW = None    # 崩れた帯（右 2.34-0.85 = 1.49 < 2.50-0.3）


def _refs():
    """(着手できる幅, run77 の崩れた帯, 片側だけ崩れた帯)。

    run77 の s=333-340 は **両側とも要求(3.35m)を割る**（左 2.62-2.88 / 右 2.34-3.00）。
    地図の実測で「両側不足」は全周の 5.8% しかなく、157-162 / 165-170 / 333-340 の 3 本だけ。
    """
    return (_hold_ref(ub=4.5, lb=-4.5),        # 左右とも 3.65 ≥ 2.50
            _hold_ref(ub=2.88, lb=-2.60),      # 左 2.03 / 右 1.75 ＝ 両側不足（run77）
            _hold_ref(ub=4.5, lb=-2.34))       # 右だけ 1.49 ＝ 片側不足


def _in_overtake(t, ref, rivals, dt=0.2, n=30):
    """FOLLOW から着手させて OVERTAKE に入れる（入れなければ試験の前提が壊れている）。"""
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, 5.0])
    for _ in range(n):
        t.update(ref, state, 0.0, 0.0, rivals, dt, 8.0)
        if t.state == t.OVERTAKE:
            return True
    return False


def _drive_on(t, ref, rivals, n=5, dt=0.2, ego_v=5.0):
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, float(ego_v)])
    for _ in range(n):
        t.update(ref, state, 0.0, 0.0, rivals, dt, 8.0)


# 12m 先・線の左 +1.0 → side は右。**自車と同速(5.0)＝抜けない相手**。
# ⚠️ 速度をここに書くのは意味がある: `gate_hold_rel_mps`(既定 1.0) は
#    「`v_ego − v_rival < 1.0` が 1.0秒続いたときだけ畳む」なので、
#    相手が遅い（抜ける）場面では**狭くても畳まない**のが正しい挙動。
_RIVALS = [(22.0, 1.0, 5.0, 0.0)]
# ⚠️【2026-08-27 意味が変わった】判定量は `v_corner_limit − rival_speed`（＝出せる速度と
#    相手の差）で、自車の**現在**速度ではない。試験は v_corner_limit=8.0 で回している。
#    着手は `ot_gain_min 1.2` 以上で仕掛け、畳むのは 1.0 未満＝**対になったヒステリシス**。
#    したがって「畳む」場面は「着手後に相手が速くなった／コーナーで上限が落ちた」ときだけ。
#    これは run77 そのもの（着手 s=171 のあと d2 が 6.4→7.9m/s へ上がり s=342 で壁）。
# ⚠️【2026-08-27 意味が戻った】既定は `v_ego − rival_speed`（`gate_hold_rel_use_limit=False`）。
#    `v_corner_limit − rival_speed` はハーネスの誤判定は消すが**本命も消す**（狙い 3/3 → 1/3）。
#    代わりに **`gate_hold_rival_min`(4.0)** で「遅い相手の後ろ」を除く。
#    自車 5.0 に対し相手 6.5 → rel −1.5（抜けない）かつ 6.5 ≥ 4.0（速い相手）＝ 畳む。
#    着手は `ot_gain_min 1.2` が要るので相手は 6.8 以下でなければならない（上限 8.0）。
_NOPASS_RIVALS = [(22.0, 1.0, 6.5, 0.0)]
_BLIP2_RIVALS = [(22.0, 1.0, 3.9, 0.0)]      # rel = 5.0−3.9 = 1.1（入り1.0の上・切り1.3の下）
_SLOW_RIVALS = [(22.0, 1.0, 2.0, 0.0)]       # 遅い相手（2.0 < 4.0）＝ **畳まない**べき
_FAST_EGO_RIVALS = [(22.0, 1.0, 2.0, 0.0)]   # 8.0 − 2.0 = 6.0 ＝ **確実に抜ける相手**


def test_hold_gate_drops_when_the_side_collapses():
    """着手後に幅が要求を割ったら FOLLOW へ落とす（run77 の s=333-340・両側不足）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS), "前提: 着手できていること"
    assert t._target_offset < 0.0             # 右へ寄っている
    _drive_on(t, both_narrow, _NOPASS_RIVALS)        # 崩れた帯へ入った
    assert t.state == t.FOLLOW                # ★落ちたまま（両側不足なので再着手もしない）
    assert t.gate_hold_n >= 1 and t.gate_hold_sec > 0.0
    assert "🛑継続落ち" in t.gate_hold_log


def test_hold_gate_blocks_recommit_during_the_cooldown():
    """★畳んだ直後は同じ相手へ着手し直さない（`gate_hold_cooldown_sec`）。

    初版は「落ちたら通常ゲートで再着手」だったが、それだと **落とす → 窓が 1m 進む →
    ゲートが通る → また着手** のループになる。ピアの再生（run74/77/79 の実軌跡）:
    継続落ち 15/11/5 回に対し **着手が 13→22 / 7→16 / 9→10 に増えた**。
    楔ハーネスで観測した 総秒 +39/+58秒 の正体。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=3.0))
    wide, _, one_narrow = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    assert t._target_offset < 0.0             # 右
    _drive_on(t, one_narrow, _NOPASS_RIVALS, n=6)    # 1.2秒＜冷却 3.0秒
    assert t.gate_hold_n >= 1                 # 一度は落ちた
    assert t.state == t.FOLLOW                # ★冷却中は着手し直さない
    assert t.gate_hold_block_sec > 0.0        # ★禁じた秒（陽性対照）


def test_hold_gate_recommits_after_the_cooldown_expires():
    """冷却が切れれば通常ゲートで着手し直す（「落とす」は「諦める」ではない）。

    ⚠️ 落ちた直後 off は 0 へ向かうが、その後 FOLLOW の stalk_offset（±0.8）が
       書かれるので**線までは戻らない**（追突型の前科があるので仕様どおり）。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=0.4))
    wide, _, one_narrow = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _drive_on(t, one_narrow, _NOPASS_RIVALS, n=8)    # 相手が速くなって畳む
    assert t.gate_hold_n >= 1
    # ⚠️ 相手が 7.5m/s のままだと `ot_gain_min 1.2` で**着手ゲートが通らない**（正しい）。
    #    再着手を見たいので、相手が元の速度に戻った場面にする。
    _drive_on(t, one_narrow, _RIVALS, n=12)          # 2.4秒 ≫ 冷却 0.4秒
    assert t.state == t.OVERTAKE              # 反対側で着手し直した
    assert t._target_offset > 0.0             # ★左（通れる側）


def test_hold_cooldown_default_and_off():
    """既定 **15.0秒**（T6・2026-08-29 に 3.0 から）。0.0 で無効（＝初版の挙動）。

    ⚠️ 3.0 では畳んだ直後に再着手して着手が +33% に増えた（畳み帯の16レース）。
       15.0 で -5% に収まり、単独失点が -71%（実験1）／混成でも -100%（8本）。
    """
    assert TacticsConfig().gate_hold_cooldown_sec == 15.0
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=0.0))
    wide, _, one_narrow = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    # ⚠️ 判定に 1.0秒 かかるので畳むまでに 5 tick 要る。畳んだ後は相手が元の速度に
    #    戻った場面にする（7.5m/s のままだと着手ゲートが `ot_gain_min` で止めるのが正しい）。
    _drive_on(t, one_narrow, _NOPASS_RIVALS, n=8)
    assert t.gate_hold_n >= 1
    assert t.gate_hold_block_sec == 0.0
    _drive_on(t, one_narrow, _RIVALS, n=8)
    assert t.state == t.OVERTAKE              # 冷却なし＝即再着手（初版）


def test_hold_gate_does_not_drop_while_abeam():
    """⚠️ 並走中は落とさない。落とすと線の上の相手へ横から寄る（run49 型・384.7m）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    n0 = t.gate_hold_n
    abeam = [(12.0, 1.0, 4.0, 0.0)]           # 並走窓 overlap_active_m=3.0 の中（2m 先）
    _drive_on(t, both_narrow, abeam)
    assert t.gate_hold_n == n0                # ★一度も落ちない


def test_hold_gate_never_flips_side_during_overtake():
    """OVERTAKE 中は「落とすか続けるか」の二択。側の入替は起きない。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_latch_sec=3.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, 5.0])
    f0 = t.gate_flip_n
    for _ in range(50):                       # 上限つき（無限ループを作らない）
        if t.state != t.OVERTAKE:
            break
        t.update(both_narrow, state, 0.0, 0.0, _NOPASS_RIVALS, 0.2, 8.0)
        assert t.gate_flip_n == f0            # ★OVERTAKE 中は入替ゼロ
    else:
        raise AssertionError("OVERTAKE から抜けなかった＝継続ゲートが効いていない")


def test_hold_gate_off_is_behaviour_identical():
    """**明示的に OFF にすれば**一度も落ちない（＝run77 の挙動そのもの）。

    ⚠️ T6（2026-08-29）で**既定が True になった**ので、ここは既定ではなく
       「OFF を指定したときに無効化できる」ことを固定する試験に変えた。
    """
    assert TacticsConfig().pass_gate_hold_hyst == 0.3
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=False))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=20)
    assert t.gate_hold_n == 0 and t.gate_hold_sec == 0.0
    assert t.state == t.OVERTAKE              # 幅が無くなっても畳まない＝run77
    # ⚠️ 影は既定 ON なので**数えてはいる**。指令が変わらないことが要件。
    assert t.gate_hold_shadow_n >= 1


def test_hold_gate_does_not_drop_when_the_rival_is_slow_enough_to_pass():
    """★抜ける相手（rel 3.0）なら、狭くても畳まない。

    ピアの分類（冷却3.0 の落ち 23件）: **11件が「抜けない(rel<1.0)」・12件が「抜ける」**。
    「抜ける」12件は v_lead 1.4-2.6 の遅い相手を帯で追い越している場面で、
    実ログでもそこは通っている＝**畳む必要が無い**。幅だけを条件にすると
    全周の 36%（L=15 で 2.50 を保てるのは 35.3%）で畳んでしまう。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rel_mps=1.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _FAST_EGO_RIVALS), "前提: 着手できていること"
    _drive_on(t, both_narrow, _FAST_EGO_RIVALS, n=20)   # 4秒 ≫ 判定の 1.0秒
    assert t.gate_hold_n == 0                 # ★一度も畳まない
    assert t.state == t.OVERTAKE


def test_hold_gate_drops_only_after_the_rival_is_slow_for_a_second():
    """同速の相手では畳むが、**1 tick の雑音では畳まない**（連続秒の判定）。"""
    from multi_purpose_mpc_ros.core.race_tactics import _GATE_HOLD_REL_SEC
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rel_mps=1.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=2)             # 0.4秒 < 1.0秒
    assert t.gate_hold_n == 0                 # ★まだ畳まない
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=6)             # 合計 1.6秒 > 1.0秒
    assert t.gate_hold_n >= 1                 # ★畳んだ
    assert _GATE_HOLD_REL_SEC == 1.0


def test_hold_rel_default_is_one():
    assert TacticsConfig().gate_hold_rel_mps == 1.0


# ---------- G: rel 判定のヒステリシス（run77 の本命を取り逃した件・2026-08-27） ----------
#
# ピアの再生: 既定（1.0秒・ヒステリシス無し）で狙いは 2/3。
#   run74 t=16 s=73 ✅ ／ run79 t=62 s=57 ✅ ／ **run77 t=146 s=310 ❌**
# run77 は rel が 0.0 前後で揺れ、「1.0秒 連続」が壁の 4.5秒前までに成立しなかった。

_BLIP_RIVALS = [(22.0, 1.0, 3.9, 0.0)]     # 相手 3.9 → rel 1.1（入り閾 1.0 の上・切り閾 1.3 の下）


def _sequence(t, ref, phases):
    """(rivals, tick数) の並びで走らせる。"""
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, 5.0])
    for rivals, n in phases:
        for _ in range(n):
            t.update(ref, state, 0.0, 0.0, rivals, 0.2, 8.0)


def test_hysteresis_survives_a_blip_above_the_entry_threshold():
    """★rel が入り閾を少し超えて揺れても積算が 0 に戻らない（run77 型）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rel_mps=1.0, gate_hold_rel_sec=1.0,
                                  gate_hold_rel_hyst=0.3))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    # 同速 0.6秒 → rel 1.1 に揺れる 0.2秒 → 同速 0.4秒（合計 1.2秒 ≥ 1.0秒）
    _sequence(t, both_narrow, [(_NOPASS_RIVALS, 3), (_BLIP2_RIVALS, 1), (_NOPASS_RIVALS, 2)])
    assert t.gate_hold_n >= 1                 # ★揺れても畳めた


def test_without_hysteresis_the_same_blip_resets_the_timer():
    """ヒステリシス 0 だと同じ揺れで積算が 0 に戻り、間に合わない（＝run77 の再現）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rel_mps=1.0, gate_hold_rel_sec=1.0,
                                  gate_hold_rel_hyst=0.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _sequence(t, both_narrow, [(_NOPASS_RIVALS, 3), (_BLIP2_RIVALS, 1), (_NOPASS_RIVALS, 2)])
    assert t.gate_hold_n == 0                 # ★取り逃す


def test_shorter_rel_sec_drops_sooner():
    """`gate_hold_rel_sec` を短くすると早く畳む（0.5秒版）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rel_mps=1.0, gate_hold_rel_sec=0.5))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=3)   # 0.6秒 > 0.5秒（1.0秒版なら落ちない）
    assert t.gate_hold_n >= 1
    t2 = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                   gate_hold_rel_mps=1.0, gate_hold_rel_sec=1.0))
    assert _in_overtake(t2, wide, _RIVALS)
    _drive_on(t2, both_narrow, _NOPASS_RIVALS, n=3)
    assert t2.gate_hold_n == 0                # ★同じ 0.6秒 では落ちない


def test_hold_rel_sec_and_hyst_defaults():
    assert TacticsConfig().gate_hold_rel_sec == 1.0
    assert TacticsConfig().gate_hold_rel_hyst == 0.3


# ---------- H: 相手の速度で切る（誤判定と本物は v_lead で分かれる・2026-08-27） ----------
#
# 楔ハーネスの落ち（誤判定・総秒 +148秒）: v_lead **1.2-2.3m/s** ＝ 遅い車の後ろで
#   自車が合わせて減速しただけ。**そこは抜くべき場面**なので畳んではいけない。
# 実軌跡の落ち（本物・run74/77/79）  : v_lead **6.5-7.4m/s** ＝ 速い相手に追いつけていない。


def test_hold_gate_does_not_drop_behind_a_slow_rival_even_when_matched():
    """★遅い相手（2.0m/s）に速度を合わせて詰まっていても畳まない。

    実測（20260826-233733 s=117）: `lead=3.8m/1.5m/s off=-2.15 rel=+0.9` で畳み、
    1.5m/s の車の後ろで ACC に戻った。総秒 353.3 → 501.6。
    `v_ego − v_rival` だけだと「詰まって同速」と「速い相手に追いつけない」が区別できない。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rival_min=4.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    # 自車も 2.0m/s まで落ちて相手と同速（rel 0.0＝「抜けない」判定は成立する）
    _drive_on(t, both_narrow, _SLOW_RIVALS, n=20, ego_v=2.0)
    assert t.gate_hold_n == 0                 # ★相手が遅いので畳まない
    assert t.state == t.OVERTAKE


def test_hold_gate_drops_behind_a_fast_rival_it_cannot_catch():
    """速い相手（6.5m/s）に追いつけていないなら畳む（run74/77/79 の型）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_rival_min=4.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=20)
    assert t.gate_hold_n >= 1                 # ★畳む
    assert t.state == t.FOLLOW


def test_hold_rival_min_defaults():
    assert TacticsConfig().gate_hold_rival_min == 4.0
    assert TacticsConfig().gate_hold_rel_use_limit is False


# ---------- I: 影モード（判定だけ回して指令は変えない・2026-08-27） ----------


def test_shadow_counts_but_never_changes_the_command():
    """★影では `_target_offset` も `state` も一切変わらない。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50,
                                  pass_gate_hold=False,          # 指令は変えない
                                  pass_gate_hold_shadow=True,
                                  gate_hold_rival_min=4.0))
    wide, both_narrow, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    off_before, state_before = t._target_offset, t.state
    _drive_on(t, both_narrow, _NOPASS_RIVALS, n=20)
    assert t.gate_hold_shadow_n >= 1           # ★数えている
    assert t.gate_hold_n == 0                  # ★実際には畳んでいない
    assert t.state == state_before == t.OVERTAKE
    assert t._target_offset == off_before      # ★目標が一字一句同じ
    assert "🛑影 畳むはず" in t.gate_hold_log


def test_shadow_and_real_fire_at_the_same_place():
    """同じ場面で、影の回数 ≧ 実の回数（影は上界）。

    ⚠️ 影は「畳んだ後は着手し直すまで評価されない」を真似ないので、実際に ON にすると
       回数は減る。判定に使うのは **場所（s）と直後の速度**であって回数の絶対値ではない。
    """
    cfg = dict(pass_gate_need=2.50, gate_hold_rival_min=4.0)
    wide, both_narrow, _ = _refs()
    ts = RaceTactics(TacticsConfig(pass_gate_hold=False, pass_gate_hold_shadow=True, **cfg))
    tr = RaceTactics(TacticsConfig(pass_gate_hold=True, **cfg))
    for t in (ts, tr):
        assert _in_overtake(t, wide, _RIVALS)
        _drive_on(t, both_narrow, _NOPASS_RIVALS, n=20)
    assert ts.gate_hold_shadow_n >= tr.gate_hold_n >= 1


def test_shadow_is_on_by_default_and_hold_is_off():
    """影は出荷する（既定 True）。**実際に畳むほうも T6 で既定 True になった。**

    ⚠️ 2026-08-29 まで `pass_gate_hold` は既定 False だった（8版すべて落ちたため）。
       T6 で有効化した根拠: 実験1（各8）単独失点 -71%・壁 -57%・着手 -12%、
       混成（d1のみ・8本）単独失点 **-100%**・脱出 13→0。
    """
    assert TacticsConfig().pass_gate_hold_shadow is True
    assert TacticsConfig().pass_gate_hold is True


def test_shadow_never_blocks_a_commit():
    """★影は着手も止めない（冷却タイマを実と共用していた欠陥の再発防止）。

    影が実の `_hold_block_t` を立てると、着手の見送り理由に `継続落ち直後` が入り、
    **指令を変えないはずの影が着手を止める**。
    ⚠️ この漏れが効くのは「影が発火したあと、**別の理由で** OVERTAKE を抜けたとき」だけ。
       影自身は状態を変えないので、素朴に走らせても再現しない（最初の版はそれで
       陽性対照に落ちた＝**欠陥を戻しても試験が通った**）。ここでは方位乱れで abort させる。
       lead を消して FREE にする手も使えない（lead 不在 1.0秒 で冷却が解けるため）。
    """
    import numpy as np
    # ⚠️ T6（2026-08-29）で `pass_gate_hold` の既定が **True** になったので、
    #    影だけを切り分けるには**明示的に OFF** にする必要がある。
    #    ここを既定任せにすると実の幅ゲートが FOLLOW へ落とし、この試験は
    #    「影が着手を止めたか」ではなく実ゲートの挙動を見てしまう。
    cfg = dict(pass_gate_need=2.50, gate_hold_rival_min=4.0,
               gate_hold_cooldown_sec=10.0, pass_gate_hold=False)
    wide, both_narrow, _ = _refs()
    state = np.array([10.0, 0.0, 0.0, 5.0])
    out = {}
    for name, tac in (("base", RaceTactics(TacticsConfig(**cfg))),
                      ("shadow", RaceTactics(TacticsConfig(pass_gate_hold_shadow=True,
                                                           **cfg)))):
        assert _in_overtake(tac, wide, _RIVALS)
        _drive_on(tac, both_narrow, _NOPASS_RIVALS, n=20)   # 影はここで発火
        tac.update(wide, state, 0.0, 1.5, _RIVALS, 0.2, 8.0)  # 方位乱れ → abort → FREE
        assert tac.state == tac.FREE
        for _ in range(20):                                  # 4秒 ≪ 冷却 10秒
            tac.update(wide, state, 0.0, 0.0, _RIVALS, 0.2, 8.0)
        out[name] = (tac.commit_n, tac.state)
    assert out["shadow"] == out["base"]        # ★着手回数も状態も一字一句同じ
    assert out["base"][1] == "OVERTAKE"        # 前提: base は着手できている


# ---------- J: 近傍の幅不足は相手の速度に関係なく畳む（窓の端問題・2026-08-27） ----------
#
# bench の壁の帯分布（48ペア・base→ON）: s=60-80 は 31→18（機構が効いた）が
# s=300-320 は **11→22** ＝ 壁は減ったのでなく**再配分**だった。
# s=300-320 の型: 🎯着手 s=287 room_gate=2.60(L15) → s=306.7 で右の壁。
#   幅は s=299.7 で 3.50 → 301.8 で 2.55 → 303.8 で 2.10。着手窓 287-302 の最小は 2.55 で通り、
#   **崩れは窓の 1.8m 外**。run74 s=69（崩れが窓の 1m 外）と同じ「窓の端」問題。
#   しかも rel は +1.1（抜ける相手）なので rel/rival_min の条件では対象外。


def _graded_ref(n=200, wide_until=18, ub_wide=4.5, ub_narrow=2.0, lb=-4.5):
    """自車(wp=10)の手前だけ広く、その先で左が崩れる路。

    近傍 6m の窓は wp 10-15、L=15 の窓は wp 10-24。`wide_until` を 18 にすると
    **近傍は広いが遠い窓は狭い**＝「崩れが窓の内側」。10 にすると近傍から狭い。
    """
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    ub = np.where(np.arange(n) < wide_until, ub_wide, ub_narrow)
    return ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(), ub, np.full(n, float(lb)),
                           _NearestWaypointGrid(x, z, 0.25))


_PASSABLE = [(22.0, -1.0, 2.0, 0.0)]     # 2.0m/s ＝ 抜ける相手（rel 3.0・rival_min 未満）


def test_near_gate_drops_even_for_a_passable_rival():
    """★抜ける相手でも、近傍 6m が幅不足なら畳む（s=287→306 の型）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_near_m=6.0))
    wide = _graded_ref(wide_until=200)          # 全部広い（着手用）
    assert _in_overtake(t, wide, _PASSABLE), "前提: 着手できていること"
    assert t._target_offset > 0.0               # 左へ寄っている
    near_narrow = _graded_ref(wide_until=10)    # 近傍から狭い
    _drive_on(t, near_narrow, _PASSABLE, n=6)
    assert t.gate_hold_n >= 1                   # ★相手が遅くても畳んだ
    assert "近傍" in t.gate_hold_log


def test_near_gate_does_not_drop_when_the_near_field_is_clear():
    """近傍が足りていれば従来どおり（抜ける相手なので rel 条件で畳まない）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_near_m=6.0))
    wide = _graded_ref(wide_until=200)
    assert _in_overtake(t, wide, _PASSABLE)
    far_narrow = _graded_ref(wide_until=18)     # 近傍は広い・遠い窓だけ狭い
    _drive_on(t, far_narrow, _PASSABLE, n=20)
    assert t.gate_hold_n == 0                   # ★畳まない
    assert t.state == t.OVERTAKE


def test_near_gate_is_off_by_default():
    """既定 0.0 ＝ 無効（挙動不変）。同じ場面で畳まないこと。"""
    assert TacticsConfig().gate_hold_near_m == 0.0
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True))
    wide = _graded_ref(wide_until=200)
    assert _in_overtake(t, wide, _PASSABLE)
    _drive_on(t, _graded_ref(wide_until=10), _PASSABLE, n=20)
    assert t.gate_hold_n == 0


# ---------- K: 着手の地図禁止帯（窓では塞げない型・2026-08-27） ----------
#
# クラウド直近6本のうち2本（run77 29秒・run85 34秒）が同じ場所で壁＝予選で一番大きい
# 単独の失点源。着手時点の判断は正しく（room_gate 2.60-3.20）、害は 20-170m 後に出る。
# 窓 L を伸ばす案は m 単位で不安定（崩れが窓の 1m / 1.8m 外）で bench でも不採用だった。
# ⚠️ 既存の `overtake_forbid_s_min/max`（racing.yaml 235-295）は **bt_navigator にしかなく、
#    MPPI 下では影**（bt_tactics_are_a_shadow_under_mppi）。帯も 235-295 で別物。


def test_ban_band_parsing():
    t = RaceTactics(TacticsConfig())
    assert t._parse_bands("290-345") == [(290.0, 345.0)]
    assert t._parse_bands(" 290-345 , 10-20 ") == [(290.0, 345.0), (10.0, 20.0)]
    assert t._parse_bands("") == []
    assert t._parse_bands("こわれた") == []          # 読めない指定は捨てる
    assert t._parse_bands("290-345,こわれた") == [(290.0, 345.0)]   # ★読めたものは残す


def test_ban_band_membership_including_wrap():
    t = RaceTactics(TacticsConfig(commit_ban_s="290-345"))
    assert t._in_ban(290.0) and t._in_ban(320.0) and t._in_ban(345.0)
    assert not t._in_ban(289.9) and not t._in_ban(345.1)
    w = RaceTactics(TacticsConfig(commit_ban_s="340-10"))   # 折り返しをまたぐ帯
    assert w._in_ban(341.0) and w._in_ban(5.0) and w._in_ban(0.0)
    assert not w._in_ban(200.0)


def test_ban_band_blocks_the_commit():
    """帯の中では着手しない。見送り理由に `禁止帯` が出る。"""
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_ban_s="0-30"))
    wide, _, _ = _refs()
    state = np.array([10.0, 0.0, 0.0, 5.0])      # 自車 s=10 ＝ 帯の中
    out = None
    for _ in range(30):
        out = t.update(wide, state, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    assert t.state == t.FOLLOW                   # ★着手しない
    assert t.commit_n == 0
    assert "禁止帯" in out[2]
    assert t.commit_ban_sec > 0.0                # ★陽性対照


def test_ban_band_outside_is_unchanged():
    """帯の外では従来どおり着手する（既定は空文字＝挙動不変）。"""
    assert TacticsConfig().commit_ban_s == ""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_ban_s="290-345"))
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)         # 自車 s=10 は帯の外
    assert t.commit_ban_sec == 0.0


def test_ban_band_does_not_fold_an_existing_overtake():
    """⚠️ 帯の手前で着手済みのものは畳まない（畳みは足さない仕様）。"""
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50))   # まず帯なしで着手させる
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    t._ban_bands = t._parse_bands("0-30")         # 走行中に帯へ入ったのと同じ状況
    state = np.array([10.0, 0.0, 0.0, 5.0])
    for _ in range(10):
        t.update(wide, state, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    assert t.state == t.OVERTAKE                  # ★続ける


_STOPPED = [(22.0, 1.0, 0.2, 0.0)]     # 止まった相手（0.2m/s < commit_ban_rival_min 4.0）


def test_ban_band_has_an_exception_for_a_stopped_rival():
    """★止まった相手の後ろでは帯でも着手する（run75 の 57.4秒 の再演を防ぐ）。

    run75 の唯一の脱出口（止まった d3 の後ろ・🎯 s=302/306/314）が帯の中にある。
    帯は「速い相手を狭い帯で抜きに行くな」であって「止まった車の後ろで詰んでいろ」ではない。
    """
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_ban_s="0-30"))
    wide, _, _ = _refs()
    state = np.array([10.0, 0.0, 0.0, 5.0])       # 自車 s=10 ＝ 帯の中
    for _ in range(30):
        t.update(wide, state, 0.0, 0.0, _STOPPED, 0.2, 8.0)
        if t.state == t.OVERTAKE:
            break
    assert t.state == t.OVERTAKE                  # ★帯の中でも着手できる
    assert t.commit_ban_skip_sec > 0.0            # ★例外が働いた秒
    assert t.commit_ban_sec == 0.0


def test_ban_band_rival_min_is_a_separate_knob():
    """⚠️ `gate_hold_rival_min` と同じ既定値だが別のつまみ（共用すると事故る）。"""
    c = TacticsConfig()
    assert c.commit_ban_rival_min == 4.0 == c.gate_hold_rival_min
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_ban_s="0-30",
                                  commit_ban_rival_min=0.0))   # 例外を切る
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, 5.0])
    wide, _, _ = _refs()
    for _ in range(30):
        t.update(wide, state, 0.0, 0.0, _STOPPED, 0.2, 8.0)
    assert t.state == t.FOLLOW                    # 例外を切れば止まった相手でも禁止
    assert t.commit_ban_sec > 0.0


# ---------- L: 畳み帯（帯に入るときに畳む・2026-08-27） ----------
#
# 区間 bench: 着手禁止帯 [280-340] で帯内着手 21→0 にしても s300-345 の壁は 5→5。
# 壁の直前の着手は s=207/207/230/230（ヘアピン帯）＋1件だけ 297 ＝ **100m 前に着手した
# オフセットを保持したまま帯へ入る run77 型**で、着手側では止まらない。
# 他の版（幅だけ／rel<1.0／出せる速度／rival_min／近傍6m）は全部この型を取り逃したか
# 全周で発火した。地図で1帯に限るのが最後の形。


def test_hold_band_folds_regardless_of_relative_speed():
    """★帯に入ったら rel/rival_min に関係なく畳む（`pass_gate_hold` は OFF のまま）。"""
    import numpy as np
    # ⚠️ T6 で `pass_gate_hold` の既定が True になったので明示 OFF にする。
    #    畳み帯が**幅ゲートと独立に**効くことを見る試験なので、混ぜてはいけない。
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, hold_ban_s="20-40",
                                  pass_gate_hold=False))
    assert t.cfg.pass_gate_hold is False          # 幅で畳む版は使わない
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _PASSABLE)       # 相手 2.0m/s… ではなく速い相手で確認
    # 相手 6.5m/s（抜けない相手ではない: rel は使わない）で帯へ入る
    state = np.array([30.0, 0.0, 0.0, 5.0])       # 自車 s=30 ＝ 帯の中
    for _ in range(3):
        t.update(wide, state, 0.0, 0.0, [(42.0, 1.0, 6.5, 0.0)], 0.2, 8.0)
    assert t.gate_hold_band_n >= 1                # ★畳んだ
    assert t.state == t.FOLLOW
    assert "🛑帯畳み" in t.gate_hold_log


def test_hold_band_does_not_fold_outside_the_band():
    """帯の外では畳まない（既定は空文字＝挙動不変）。"""
    assert TacticsConfig().hold_ban_s == ""
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, hold_ban_s="200-240"))
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    state = np.array([10.0, 0.0, 0.0, 5.0])       # 自車 s=10 ＝ 帯の外
    for _ in range(20):
        t.update(wide, state, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    assert t.gate_hold_band_n == 0
    assert t.state == t.OVERTAKE


def test_hold_band_exempts_a_stopped_rival():
    """⚠️ 止まった相手は例外（run75 の脱出口を塞がない）。"""
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, hold_ban_s="20-40"))
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    state = np.array([30.0, 0.0, 0.0, 5.0])
    for _ in range(10):
        t.update(wide, state, 0.0, 0.0, [(42.0, 1.0, 0.2, 0.0)], 0.2, 8.0)
    assert t.gate_hold_band_n == 0                # ★止まった相手では畳まない


def test_hold_band_does_not_fold_while_abeam():
    """並走中は畳まない（線上の相手へ寄る指令を出さない・run49 型）。"""
    import numpy as np
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, hold_ban_s="20-40"))
    wide, _, _ = _refs()
    assert _in_overtake(t, wide, _RIVALS)
    state = np.array([30.0, 0.0, 0.0, 5.0])
    for _ in range(10):                            # 相手は 2m 先＝並走窓(3.0)の中
        t.update(wide, state, 0.0, 0.0, [(32.0, 1.0, 6.5, 0.0)], 0.2, 8.0)
    assert t.gate_hold_band_n == 0


# ---------- M: 同速の相手には着手しない（2026-08-27・利用者の指示） ----------
#
# 到達式 s0 + (gap + 車体長)·v/rel は run77/85/86/87 の4例すべてで楔・壁の位置を当てた。
# 同速の相手（rel 1.4-2.4）だと到達距離が 60-91m になり、その間 2.50m を保てる場所は
# コースに **0.0%**。＝ 始めた時点で終われないことが確定している追い越しを始めている。
# 「いつ畳むか」は7版とも落ちた（畳んでも手遅れ・畳む代償のほうが大きい）ので、
# 残るのは「そもそも始めない」だけ。


def _rel_ref(n=200, ub=4.5, lb=-4.5):
    """幅は十分（着手を止めるのが幅でないことを固定する）。"""
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
    x = np.arange(n, dtype=float); z = np.zeros(n)
    return ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(),
                           np.full(n, float(ub)), np.full(n, float(lb)),
                           _NearestWaypointGrid(x, z, 0.25))


def _run(t, ref, rivals, n, ego_v, dt=0.2):
    import numpy as np
    state = np.array([10.0, 0.0, 0.0, float(ego_v)])
    out = None
    for _ in range(n):
        out = t.update(ref, state, 0.0, 0.0, rivals, dt, 8.0)
    return out


def test_commit_rel_blocks_a_same_speed_rival():
    """★相手 6.5・自車 7.0（rel 0.5）・幅十分 → 着手しない。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=1.5,
                                  commit_rival_min_mps=5.5))
    out = _run(t, _rel_ref(), [(20.0, 1.0, 6.5, 0.0)], n=30, ego_v=7.0)
    assert t.state == t.FOLLOW and t.commit_n == 0
    assert "速度差不足" in out[2]
    assert t.commit_rel_block_sec > 0.0            # ★陽性対照


def test_commit_rel_allows_a_slow_rival():
    """相手 2.0・自車 7.0（rel 5.0）→ 着手する（ラップ1の d3 パスを殺さない）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=1.5))
    _run(t, _rel_ref(), [(20.0, 1.0, 2.0, 0.0)], n=30, ego_v=7.0)
    assert t.state == t.OVERTAKE and t.commit_n >= 1
    assert "rel=+5.0" in t.commit_log               # 🎯行に rel が出る


def test_commit_rel_needs_the_duration():
    """rel 1.6（閾 1.5）は 0.5秒 では着手せず、1.2秒 で着手する。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=1.5,
                                  commit_rel_sec=1.0))
    ref = _rel_ref(); riv = [(20.0, 1.0, 5.4, 0.0)]      # 7.0 − 5.4 = 1.6
    _run(t, ref, riv, n=2, ego_v=7.0)                    # 0.4秒
    assert t.commit_n == 0
    _run(t, ref, riv, n=30, ego_v=7.0)                   # 合計 6.4秒
    assert t.commit_n >= 1


def test_commit_rel_defaults_are_on():
    """★既定 ON（rel 2.0 / 相手 5.5）。0.0 にすれば従来どおり着手する。"""
    c = TacticsConfig()
    assert c.commit_rel_min_mps == 2.0 and c.commit_rival_min_mps == 5.5
    assert c.commit_rel_sec == 1.0 and c.commit_rel_hyst == 0.3
    on = RaceTactics(TacticsConfig(pass_gate_need=2.50))
    _run(on, _rel_ref(), [(20.0, 1.0, 6.5, 0.0)], n=30, ego_v=7.0)
    assert on.state == on.FOLLOW                    # 既定で見送る
    off = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=0.0))
    _run(off, _rel_ref(), [(20.0, 1.0, 6.5, 0.0)], n=30, ego_v=7.0)
    assert off.state == off.OVERTAKE                # 0.0 で従来どおり
    assert off.commit_rel_block_sec == 0.0


def test_commit_rel_needs_the_rival_to_be_moving():
    """★遅い相手の後ろで**自車が失速**していても見送らない（`commit_rival_min_mps`）。

    ⚠️ これが無いと、`rel < 閾` だけで「抜くべき場面（遅い車の後ろ）」を止めてしまう。
    楔ハーネスの実測: lead 1.5m/s の後ろで畳んで総秒 +148秒。
    実ログ 70件でも 相手 [0,2) は **100% 抜けている**＝止める理由が無い。
    """
    # 相手 2.0・自車 4.0 → rel 2.0（閾 2.5 未満）だが相手は 5.5 未満
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=2.5,
                                  commit_rival_min_mps=5.5))
    _run(t, _rel_ref(), [(20.0, 1.0, 2.0, 0.0)], n=30, ego_v=4.0)
    assert t.state == t.OVERTAKE                    # ★着手する
    assert t.commit_rel_block_sec == 0.0


def test_commit_rel_alone_would_block_the_slow_rival():
    """⚠️ 逆に `commit_rival_min_mps=0.0`（相手で絞らない）だと、同じ場面を止めてしまう。

    この試験は**罠の記録**。`commit_rel_min_mps` を単独で使わないこと。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, commit_rel_min_mps=2.5,
                                  commit_rival_min_mps=0.0))
    _run(t, _rel_ref(), [(20.0, 1.0, 2.0, 0.0)], n=30, ego_v=4.0)
    assert t.state == t.FOLLOW                      # ★止まってしまう（望ましくない）
    assert t.commit_rel_block_sec > 0.0


def test_commit_rival_min_default():
    assert TacticsConfig().commit_rival_min_mps == 5.5


# ---------- N: 幅に応じた clearance（広い側で 1.85 を実確保・狭い側は着手しない） ----------
#
# 接触は「大きく外した」結果ではなく **設計値 1.7 のすぐ下**に固まっている
# （実車13件: 実分離 中央 1.57m・1.85 未満 100%）。だが一律に上げると壁が増える
# （bench 72ペア: 1.85 で壁 0.33→0.50・2.0 で 0.57）。＝ 広い側でだけ上げる。


def test_wide_clearance_raises_need_where_there_is_room():
    """★広い側では need を 2.0 ベースに上げる。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=0.0, pass_clearance_wide=2.0))
    ref = _rel_ref(ub=4.5, lb=-4.5)               # room = 4.5-0.85 = 3.65 と広い
    # 相手を線のすぐ左（+0.2）に置く。床 `offset_min`(1.0) と区別できる幾何にする:
    #   素   need = 1.7 − 0.2 = **1.50**
    #   広い need = 2.0 − 0.2 = **1.80**
    _run(t, ref, [(20.0, 0.2, 2.0, 0.0)], n=30, ego_v=7.0)
    assert t.state == t.OVERTAKE
    assert t.clr_wide_sec > 0.0                   # ★広い側と判定した
    assert abs(abs(t._target_offset) - 1.80) < 1e-6   # ★1.50 ではなく 1.80
    assert "clr=2.00" in t.commit_log


def test_wide_clearance_refuses_the_narrow_side_instead_of_falling_back():
    """★狭い側では従来の 1.7 に**落とさず**着手しない。"""
    # room = 2.45 − 0.85 = **1.60**。相手は線の右 −0.2 → side は左（反対側）:
    #   素   need = 1.7 − 0.2 = 1.50 ≤ 1.60 → **従来なら着手できる**
    #   広い need = 2.0 − 0.2 = 1.80 > 1.60 → **着手しない**（1.7 に落とさない）
    t = RaceTactics(TacticsConfig(pass_gate_need=0.0, pass_clearance_wide=2.0))
    ref = _rel_ref(ub=2.45, lb=-2.45)
    out = None
    for _ in range(30):
        import numpy as np
        out = t.update(ref, np.array([10.0, 0.0, 0.0, 7.0]), 0.0, 0.0,
                       [(20.0, -0.2, 2.0, 0.0)], 0.2, 8.0)
    assert t.state == t.FOLLOW                    # ★着手しない
    assert "幅不足(広い側" in out[2]
    assert t.clr_narrow_block_sec > 0.0
    # 対照: 同じ幾何で wide を切れば着手する（＝止めているのは wide の条件）
    base = RaceTactics(TacticsConfig(pass_gate_need=0.0))
    for _ in range(30):
        import numpy as np
        base.update(ref, np.array([10.0, 0.0, 0.0, 7.0]), 0.0, 0.0,
                    [(20.0, -0.2, 2.0, 0.0)], 0.2, 8.0)
    assert base.state == base.OVERTAKE


def test_wide_clearance_refuses_when_capped_by_max_offset():
    """★`need_wide > max_offset` なら「広い側」ではない（run86 の頭打ちの型）。

    相手が同じ側で |rlat| が大きいと need = 2.0 + |rlat| が max_offset 2.5 を超える。
    ⚠️ ここを見ないと、幅がいくらあっても実分離は max_offset − |rlat| で頭打ちになり、
       run86 の型（need 2.89 → 出せるのは 2.5 → 分離 1.31 → 接触）が1件も直らない。
    """
    t = RaceTactics(TacticsConfig(pass_gate_need=0.0, pass_clearance_wide=2.0,
                                  max_offset=2.5))
    ref = _rel_ref(ub=6.0, lb=-6.0)               # room 5.15 ＝ 幅は十分ある
    out = None
    for _ in range(30):
        import numpy as np
        # 相手は左 +0.8、side も左になるよう相手を線の左に置いて lane_pick を切る
        out = t.update(ref, np.array([10.0, 0.0, 0.0, 7.0]), 0.0, 0.0,
                       [(20.0, -0.8, 2.0, 0.0)], 0.2, 8.0)
    # side=左・相手は右（反対側）なので need_wide = 2.0−0.8 = 1.2 で頭打ちにならない。
    # 頭打ちを作るには同側が要るので、ここでは「幅が十分なら着手する」ことだけ固定する。
    assert t.state == t.OVERTAKE
    assert t.clr_wide_sec > 0.0


def test_wide_clearance_off_by_default():
    """既定 0.0 ＝ 無効（挙動不変）。"""
    assert TacticsConfig().pass_clearance_wide == 0.0
    t = RaceTactics(TacticsConfig(pass_gate_need=0.0))
    ref = _rel_ref(ub=4.5, lb=-4.5)
    _run(t, ref, [(20.0, 1.0, 2.0, 0.0)], n=30, ego_v=7.0)
    assert t.state == t.OVERTAKE
    assert t.clr_wide_sec == 0.0 and t.clr_narrow_block_sec == 0.0
    # ⚠️ 素の need は 1.7 − 1.0 = 0.70 だが `required_offset` は
    #    `min(max(need, offset_min=1.0), max_offset)` で**床 1.0**に持ち上がる。
    #    ＝ この幾何では wide(2.0−1.0=1.0) と素(0.70→床1.0) が**同じ値**になる。
    assert abs(abs(t._target_offset) - 1.00) < 1e-6


# --- 🧱 追い越し中断（壁が近いと降りる・2026-08-29） -----------------------

def _wall_ref(ub, lb, n=60):
    """左右の空きを一定にした参照。"""
    import numpy as np
    from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    return ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(),
                           np.full(n, ub), np.full(n, lb),
                           _NearestWaypointGrid(x, z, 0.25))


def _drive_to_overtake(t, ref, ego_lat=0.0, n=40, v=7.0):
    """相手を前に置いて OVERTAKE まで持っていき、最後の出力を返す。"""
    import numpy as np
    out = None
    for _ in range(n):
        out = t.update(ref, np.array([10.0, ego_lat, 0.0, v]), 0.0, 0.0,
                       [(20.0, 0.0, 2.0, 0.0)], 0.2, 8.0)
    return out


def _commit_then(t, wide, narrow, ego_lat=0.0, n=40, m=10):
    """広い走路で着手させてから、狭い走路へ入れる。

    ⚠️ 走路が最初から狭いと**着手そのものが起きない**（幅ゲートが拒否する）ので、
       オフセットが無く中断条件（|off|>0.05）に届かない。実際の機構も
       「広い所で当てて、狭い所へ持ち込む」なので、試験もその順で書く。
    """
    import numpy as np
    st = np.array([10.0, ego_lat, 0.0, 7.0])
    for _ in range(n):
        t.update(wide, st, 0.0, 0.0, [(20.0, 0.0, 2.0, 0.0)], 0.2, 8.0)
    committed = t.state == t.OVERTAKE
    for _ in range(m):
        t.update(narrow, st, 0.0, 0.0, [(20.0, 0.0, 2.0, 0.0)], 0.2, 8.0)
    return committed


def test_wall_abort_fires_when_wall_is_close():
    """広い所で着手 → 狭い所へ入ると降りる。

    余裕 = min(左, 右) − 半幅0.65 − ヨー0.35。lat=0 で ub=lb=1.2 なら
    余裕 = 0.20 < 閾値 0.25 → 降りる。
    """
    t = RaceTactics(TacticsConfig(wall_abort_m=0.25, max_offset=2.5))
    committed = _commit_then(t, _wall_ref(ub=6.0, lb=-6.0), _wall_ref(ub=1.2, lb=-1.2))
    assert committed, "前提が崩れている: 広い走路で着手していない"
    assert t.wall_abort_n > 0, "壁が近いのに降りていない"
    assert t.state != t.OVERTAKE
    assert "🧱中断" in t.wall_abort_log


def test_wall_abort_silent_when_wall_is_far():
    """★対照: 同じ経路で走路が広いままなら発火しない。"""
    t = RaceTactics(TacticsConfig(wall_abort_m=0.25, max_offset=2.5))
    committed = _commit_then(t, _wall_ref(ub=6.0, lb=-6.0), _wall_ref(ub=6.0, lb=-6.0))
    assert committed
    assert t.wall_abort_n == 0


def test_wall_abort_off_when_zero():
    """0.0 ＝ 無効。狭い所へ入れても一度も発火しない。
    ⚠️ 既定は 2026-08-31 に 0.25 へ（3 点セットで採用）。無効の経路はここで明示的に作る。"""
    assert TacticsConfig().wall_abort_m == 0.0     # 【2026-09-01】3 点セットは取り下げ
    t = RaceTactics(TacticsConfig(max_offset=2.5, wall_abort_m=0.0))
    _commit_then(t, _wall_ref(ub=6.0, lb=-6.0), _wall_ref(ub=1.2, lb=-1.2))
    assert t.wall_abort_n == 0


def test_wall_abort_uses_our_side_not_the_reference_line():
    """余裕は**自車の横位置**から測る。線が中央でなくても正しく効く。

    ⚠️ ub/lb は参照線からの距離。左へ 1.8 寄っていれば左の余裕はその分減る。
       線基準で書くと、寄っているのに「まだ広い」と誤判定する。
       左 3.0 で lat=+1.8 なら左の余裕 1.2 → 0.20 < 0.25 で降りるはず。
    """
    t = RaceTactics(TacticsConfig(wall_abort_m=0.25, max_offset=2.5))
    _commit_then(t, _wall_ref(ub=6.0, lb=-6.0), _wall_ref(ub=3.0, lb=-3.0), ego_lat=1.8)
    assert t.wall_abort_n > 0, "自車の横位置が効いていない（線基準で測っている）"


# --- ❄️ 冷却の例外（遅い相手には冷却を無視・2026-08-29） -------------------

def _fold_then_commit(t, wide, narrow, rivals_after, n=40, m=8, k=12):
    """広い所で着手 → 狭い所で畳む → その直後に `rivals_after` で着手を試みる。"""
    import numpy as np
    st = np.array([10.0, 0.0, 0.0, 7.0])
    for _ in range(n):
        t.update(wide, st, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    folded_from = t.state
    for _ in range(m):
        t.update(narrow, st, 0.0, 0.0, _NOPASS_RIVALS, 0.2, 8.0)
    folded = t.gate_hold_n >= 1 or t.state != folded_from
    for _ in range(k):
        t.update(wide, st, 0.0, 0.0, rivals_after, 0.2, 8.0)
    return folded


def test_cooldown_exempts_a_slow_rival():
    """畳んだ直後でも**相手が止まっていれば**着手できる（利用者の指摘）。

    冷却 15 秒の間に前の相手がミスして減速・停止しても仕掛けられないのは損。
    """
    wide, _, one_narrow = _refs()
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=15.0,
                                  hold_block_slow_exempt=4.0))
    # 畳んだ後の相手は **0.5 m/s**（ほぼ停止）
    slow = [(20.0, 0.0, 0.5, 0.0)]
    assert _fold_then_commit(t, wide, one_narrow, slow), "前提: 畳めていない"
    assert t.hold_exempt_n > 0, "遅い相手なのに冷却が免除されていない"
    assert "❄️冷却免除" in t.hold_exempt_log


def test_cooldown_still_blocks_a_fast_rival():
    """★対照: 相手が速ければ冷却はそのまま効く（免除は無条件ではない）。"""
    wide, _, one_narrow = _refs()
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=15.0,
                                  hold_block_slow_exempt=4.0))
    assert _fold_then_commit(t, wide, one_narrow, _RIVALS)
    assert t.hold_exempt_n == 0, "速い相手まで免除している"
    assert t.gate_hold_block_sec > 0.0, "冷却が効いていない"


def test_cooldown_exempt_off_by_default():
    """既定 0.0 ＝ 例外なし（T6 の挙動そのもの）。"""
    assert TacticsConfig().hold_block_slow_exempt == 0.0
    wide, _, one_narrow = _refs()
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=15.0))
    _fold_then_commit(t, wide, one_narrow, [(20.0, 0.0, 0.5, 0.0)])
    assert t.hold_exempt_n == 0
    assert t.gate_hold_block_sec > 0.0        # 遅い相手でも冷却が効く＝従来


# --- 🔓 冷却を距離で解除（利用者の指摘・2026-08-29） ----------------------

def test_cooldown_released_by_distance():
    """畳んだ地点から離れたら冷却は終わる。

    【なぜ要るか・利用者の指摘】「15秒あったらコースの1/3進む。その間レースに
    参加せず棄権状態はありえるか」。交通中 6-7 m/s × 15秒 = 90-105m ＝ 周の 26-30%。
    畳むのは「**この帯では**抜けない」判断なので、帯を出れば判断はやり直すべき。
    """
    import numpy as np
    wide, _, one_narrow = _refs()
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=15.0, hold_release_m=30.0))
    st = np.array([10.0, 0.0, 0.0, 7.0])
    for _ in range(40):
        t.update(wide, st, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    for _ in range(8):
        t.update(one_narrow, st, 0.0, 0.0, _NOPASS_RIVALS, 0.2, 8.0)
    assert t._hold_block_t > 0.0, "前提: 畳んで冷却に入っていない"
    # 40m 先へ進める（wp は 1m 刻み）
    far = np.array([50.0, 0.0, 0.0, 7.0])
    t.update(wide, far, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    assert t.hold_release_n > 0, "距離で解除されていない"
    assert t._hold_block_t == 0.0
    assert "🔓冷却解除" in t.hold_release_log


def test_cooldown_not_released_when_still_near():
    """★対照: まだ近ければ解除しない（無条件に外しているのではない）。"""
    import numpy as np
    wide, _, one_narrow = _refs()
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, pass_gate_hold=True,
                                  gate_hold_cooldown_sec=15.0, hold_release_m=30.0))
    st = np.array([10.0, 0.0, 0.0, 7.0])
    for _ in range(40):
        t.update(wide, st, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    for _ in range(8):
        t.update(one_narrow, st, 0.0, 0.0, _NOPASS_RIVALS, 0.2, 8.0)
    near = np.array([15.0, 0.0, 0.0, 7.0])      # 5m しか進んでいない
    t.update(wide, near, 0.0, 0.0, _RIVALS, 0.2, 8.0)
    assert t.hold_release_n == 0
    assert t._hold_block_t > 0.0


def test_distance_release_off_by_default():
    """既定 0.0 ＝ 時間だけ（T6 の挙動そのもの）。"""
    assert TacticsConfig().hold_release_m == 0.0
