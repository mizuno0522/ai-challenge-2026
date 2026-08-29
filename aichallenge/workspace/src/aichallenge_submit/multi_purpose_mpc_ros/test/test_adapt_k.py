"""K の自動調整（2026-08-30）。①窓不足では動かない ②短い窓の p95 が閾値超で 1 段下げ ③長い窓の p95 が閾値未満で 1 段上げ
④上限/下限で止まる ⑤下げは上げより優先（短い窓が悪ければ長い窓が良くても下げる）。"""
from multi_purpose_mpc_ros.core.adapt_k import next_k


def test_not_enough_samples_does_nothing():
    assert next_k(512, [5.0] * 30) is None


def test_short_window_bad_steps_down_immediately():
    ms = [8.0] * 540 + [25.0] * 60          # 直近 60 本が 25 ms
    assert next_k(512, ms) == 384
    assert next_k(768, ms) == 512


def test_long_window_good_steps_up():
    ms = [8.0] * 600
    assert next_k(256, ms) == 384
    assert next_k(512, ms) == 768
    assert next_k(512, ms, allow_up=False) is None      # 下げた直後の冷却中は上げない
    assert next_k(256, [8.0] * 300) is None              # 窓 600 未満では上げない


def test_bounds():
    assert next_k(256, [30.0] * 60) is None          # 下限
    assert next_k(768, [5.0] * 600) is None          # 上限


def test_down_wins_over_up_and_middle_band_holds():
    ms = [5.0] * 540 + [25.0] * 60
    assert next_k(512, ms) == 384
    ms = [15.0] * 600                                # 10 < p95 < 20 → 据え置き
    assert next_k(512, ms) is None
