"""W1: 追い越し所要距離を「抜く間に出せる速度」で計算する（2026-09-11 §108）。

【欠陥】`pass_length(v, v_rival)` は自車の**現在**速度を使う。遅い車の後ろでは自車も 3 m/s まで
落ちるので rel が下限 1.0 に潰れ、L が上限 15 m に張り付く（荒らし入り 8 レースで
「通れない(15m先まで)」4018 tick）。抜くときは車線を出て加速するので、現在速度は物理的に誤り。

★固定するのは「遅い相手のときだけ変わる」こと。同速の相手・発進では L が 1 bit も変わらない
  ＝過去 4 回失敗した「門を一律に緩める」処置と**同じものではない**ことの証拠。
"""
from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig, pass_length


def _L(v_ego, v_rival, v_plan):
    return pass_length(v_ego, v_rival, TacticsConfig(pass_v_plan_mps=v_plan))


def test_default_is_untouched():
    assert TacticsConfig().pass_v_plan_mps == 0.0
    for v, vr in ((3.0, 2.5), (8.0, 6.0), (0.3, 0.2), (9.0, 2.0)):
        assert _L(v, vr, 0.0) == pass_length(v, vr, TacticsConfig())


def test_slow_rival_no_longer_pins_to_max():
    """★本命: 2.5 m/s の車の後ろで 3 m/s に落ちていても、L は上限 15 に張り付かない。"""
    assert _L(3.0, 2.5, 0.0) == 15.0, "前提: 従来は上限に張り付く"
    L = _L(3.0, 2.5, 8.0)
    assert L < 10.0, f"遅い相手なのに L={L:.1f}（8.7 m 前後を期待）"


def test_same_speed_rival_is_unchanged():
    """同速の相手では rel が下限のままなので L は従来どおり上限（＝門を緩めていない）。"""
    for v, vr in ((6.0, 6.0), (7.0, 6.5), (8.0, 7.5)):
        assert _L(v, vr, 8.0) == _L(v, vr, 0.0) == 15.0


def test_start_is_unchanged():
    """発進（両者ほぼ 0）では下限 8 のまま＝発進の着手を殺さない（TTC 版が −73 m 払った罠）。"""
    for v, vr in ((0.0, 0.0), (0.5, 0.3), (1.0, 0.8)):
        assert _L(v, vr, 8.0) == _L(v, vr, 0.0) == 8.0


def test_faster_ego_than_plan_uses_ego():
    """自車が計画速度より速いなら現在速度をそのまま使う（max なので）。"""
    assert _L(9.0, 2.0, 8.0) == _L(9.0, 2.0, 0.0)
