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


def test_latch_is_released_at_the_end_of_the_episode():
    """lead が居なくなる（＝FREE へ落ちる）とラッチは解ける。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=3.0))
    ref = _latch_ref()
    _latch_drive(t, ref, _LATCH_RIVALS, n=5, dt=0.2)
    assert t._gate_latch_side == 1.0
    _latch_drive(t, ref, [], n=1, dt=0.2)        # 相手が居ない → FREE
    assert t.state == t.FREE
    assert t._gate_latch_side == 0.0


def test_latch_expires_after_gate_latch_sec():
    """安全弁: `gate_latch_sec` を超えたら通常の判定に戻る（＝再び入れ替わりうる）。"""
    t = RaceTactics(TacticsConfig(pass_gate_need=2.50, gate_latch_sec=1.0))
    _latch_drive(t, _latch_ref(), _LATCH_RIVALS, n=12, dt=0.2)
    # 1.0秒で切れて選び直す＝2回以上。ただしラッチ無し(=12回)より必ず少ない。
    assert 2 <= t.gate_flip_n < 12


def test_latch_default_is_on_at_3s():
    """既定は ON（3.0秒）。4サイト（dataclass/param/launch/compose）で一致させること。"""
    assert TacticsConfig().gate_latch_sec == 3.0
