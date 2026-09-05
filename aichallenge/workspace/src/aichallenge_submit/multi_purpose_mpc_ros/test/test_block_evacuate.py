"""BLOCK 退避（2026-09-05・台帳 §55・§57）。

【なぜ要るか】新 AWSIM の BLOCK: ゾーン内で slow 以下のまま速い車が居ると 20 秒
（バイナリの判定式＋実測 4 件で確定）。実測 4 件は全部「罰の制限速度 1.39 で這っている車」で、
lat −3.3 に居た車は無事だった。処置は「這うことになったらゾーンの外へ横移動」。

固定すること:
  ① 既定 OFF（zone 0/0）では一字一句従来どおり
  ② ゾーン内で這っている（v<1.6 が 0.3 秒継続）ときだけ発火
  ③ 退避先は corridor の上下限でクランプ＝壁へは寄せない・余裕のある側を選ぶ
  ④ ★速度（cap）には一切触らない — 臆病化ゼロの構造的保証
  ⑤ attacker 条件を設定したら、後方に速い車が居ないと発火しない
  ⑥ ゾーン外・速く走れている間は何もしない
"""
import math

import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _ref(n=300, ub=6.0, lb=-6.0):
    x = np.arange(n, dtype=float); y = np.zeros(n)
    return ReferenceArrays(x, y, np.zeros(n), np.zeros(n), x.copy(),
                           np.full(n, ub), np.full(n, lb),
                           _NearestWaypointGrid(x, y, 0.25))


def _tac(**kw):
    return RaceTactics(TacticsConfig(**kw))


def _run(t, ref, x, v, rivals=(), n=6, dt=0.1):
    out = None
    for _ in range(n):
        out = t.update(ref, (x, 0.0, 0.0, v), 0.0, 0.0, list(rivals), dt, float("inf"))
    return out


def test_default_off_identity():
    assert TacticsConfig().block_zone_s1 == 0.0
    ref = _ref()
    a = _tac(); b = _tac()
    for _ in range(10):
        ra = a.update(ref, (60.0, 0.0, 0.0, 1.0), 0.0, 0.0, [], 0.1, float("inf"))
        rb = b.update(ref, (60.0, 0.0, 0.0, 1.0), 0.0, 0.0, [], 0.1, float("inf"))
        assert ra == rb
    assert a.block_evac_sec == 0.0


def test_no_rivals_means_no_evac_by_default():
    """公式意味論: 相手が居なければ hot になり得ない → 既定（attacker 7.5）では発火しない。"""
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0)
    ref = _ref()
    _, _, diag = _run(t, ref, 60.0, 1.0)
    assert "BLOCK退避" not in diag


def test_official_thresholds():
    """公式値（sw-class.html・2026-09-05）が既定であること。27km/h = 7.5m/s・罰 20 秒。"""
    c = TacticsConfig()
    assert c.block_slow_mps == 7.5
    assert c.block_attacker_mps == 7.5


def test_fires_when_crawling_in_zone():
    # attacker 不問（=0）で機構そのものを見る。既定は公式値 7.5（相手なしでは発火しない）
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=0.0)
    ref = _ref()
    cap, off, diag = _run(t, ref, 60.0, 1.0)       # 0.6 秒 這う
    assert off > 0.0                                # 余裕は両側同じ→上側（+）
    assert "BLOCK退避" in diag
    assert t.block_evac_sec > 0.0


def test_lead_in_arms_before_zone():
    """★助走域: ゾーン手前 25m でも、遅ければ退避を武装する（hot 中の低速進入は即発火・猶予なしのため）。"""
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=0.0)
    ref = _ref()
    _, off, diag = _run(t, ref, 30.0, 1.0)          # s=30 = 手前 20m（lead 25 の内側）
    assert "BLOCK退避" in diag
    t2 = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=0.0)
    _, _, diag2 = _run(t2, ref, 20.0, 1.0)          # 手前 30m（lead の外）
    assert "BLOCK退避" not in diag2


def test_silent_when_fast_or_outside():
    """⑥ 速く走れている・ゾーン外では何もしない。"""
    ref = _ref()
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0)
    _, off, diag = _run(t, ref, 60.0, 8.0)          # 27km/h 超＝対象外
    assert "BLOCK退避" not in diag
    t2 = _tac(block_zone_s0=50.0, block_zone_s1=70.0)
    _, off2, diag2 = _run(t2, ref, 110.0, 1.0)      # ゾーン外（後方・lead の外）
    assert "BLOCK退避" not in diag2
    assert t2.block_evac_sec == 0.0


def test_jittery_rival_speed_still_fires():
    """★実走で踏んだバグの再発防止: 相手の V2X 速度が 7.5 を挟んで揺れても発火する。
    即リセット式は 4 レース・武装条件のべ 221 秒で発火 0 だった（漏れ積分＋1 秒記憶で直す）。"""
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=7.5)
    ref = _ref()
    fired = False
    for k in range(20):
        rv = 7.8 if k % 2 == 0 else 7.2      # 1 tick ごとに閾を跨いで揺れる
        _, off, diag = t.update(ref, (60.0, 0.0, 0.0, 1.0), 0.0, 0.0,
                                [(50.0, 0.5, rv, 0.0)], 0.1, float("inf"))
        fired = fired or ("BLOCK退避" in diag)
    assert fired


def test_arm_delay_prevents_flicker():
    """② 0.3 秒未満の這いでは発火しない。"""
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0)
    ref = _ref()
    _, off, diag = _run(t, ref, 60.0, 1.0, n=2)     # 0.2 秒
    assert "BLOCK退避" not in diag


def test_evac_clamped_by_corridor():
    """③ 余裕のある側を選び、corridor の 0.5m 内側でクランプ。"""
    ref = _ref(ub=1.2, lb=-6.0)                     # 左が狭い→右（負）へ
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_evac_lat=3.0, block_attacker_mps=0.0)
    _, off, _ = _run(t, ref, 60.0, 1.0)
    assert off < 0.0                                # 広い側（負）
    assert abs(off) <= 3.0
    ref2 = _ref(ub=6.0, lb=-1.2)                    # 右が狭い→左（正）へ
    t2 = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_evac_lat=3.0, block_attacker_mps=0.0)
    _, off2, _ = _run(t2, ref2, 60.0, 1.0)
    assert off2 > 0.0
    # 両側とも狭ければ量が縮む
    ref3 = _ref(ub=1.4, lb=-1.2)
    t3 = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_evac_lat=3.0, block_attacker_mps=0.0)
    _, off3, _ = _run(t3, ref3, 60.0, 1.0)
    assert abs(off3) <= 0.9 + 1e-9                  # 1.4-0.5


def test_cap_untouched():
    """④ ★速度には一切触らない。"""
    ref = _ref()
    on = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=0.0)
    off_ = _tac()
    for _ in range(10):
        c1, _, _ = on.update(ref, (60.0, 0.0, 0.0, 1.0), 0.0, 0.0, [], 0.1, float("inf"))
        c2, _, _ = off_.update(ref, (60.0, 0.0, 0.0, 1.0), 0.0, 0.0, [], 0.1, float("inf"))
        assert c1 == c2


def test_attacker_gate():
    """⑤ attacker 条件つきなら、後方に速い車が居るときだけ発火。"""
    ref = _ref()
    kw = dict(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=2.0)  # 閾は試験用に低く
    # 後方 10m に 5m/s → 発火
    t = _tac(**kw)
    _, _, diag = _run(t, ref, 60.0, 1.0, rivals=[(50.0, 0.5, 5.0, 0.0)])
    assert "BLOCK退避" in diag
    # 後方の車が遅い（1.0m/s）→ 発火しない
    t2 = _tac(**kw)
    _, _, diag2 = _run(t2, ref, 60.0, 1.0, rivals=[(50.0, 0.5, 1.0, 0.0)])
    assert "BLOCK退避" not in diag2
    # 公式のアタッカーは「レーン内の速い車」＝前後は不問。前方 10m の速い車でも武装する
    t3 = _tac(**kw)
    _, _, diag3 = _run(t3, ref, 60.0, 1.0, rivals=[(70.0, 0.5, 5.0, 0.0)])
    assert "BLOCK退避" in diag3
    # 遠い（40m 超）は不問
    t4 = _tac(**kw)
    _, _, diag4 = _run(t4, ref, 60.0, 1.0, rivals=[(110.0, 0.5, 5.0, 0.0)])
    assert "BLOCK退避" not in diag4


def test_stopped_car_not_armed():
    """完全停止（v<0.05）は BLOCK の対象外（slow の定義は「這い」）— 誤発火させない。"""
    t = _tac(block_zone_s0=50.0, block_zone_s1=70.0, block_attacker_mps=0.0)
    ref = _ref()
    _, _, diag = _run(t, ref, 60.0, 0.0)
    assert "BLOCK退避" not in diag
