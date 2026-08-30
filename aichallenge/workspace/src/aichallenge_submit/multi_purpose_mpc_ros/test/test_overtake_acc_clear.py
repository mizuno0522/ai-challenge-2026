"""OVERTAKE 中も寄り切るまで ACC の cap を残す（`overtake_acc_clear_m`）。

背景（docs/issue_tree_traffic_loss.md §20）: OVERTAKE に入ると `cap=inf` になり車間管理が丸ごと外れる。
クラウド 120-128 の区間単位の帰属では、遅い時間の 56-99% が「相手の後ろ」で、その大半が
**A-stop＝抜けずに 1 m/s 未満まで落ちる 23-83 秒**。相手（CUDA）は同じ A-slow が 0 秒で、
着手を横オフセットの計画としか結び付けておらず速度制御を外していない。
"""
import pytest
from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig


def test_default_is_off():
    """既定 0.0＝従来どおり（2026-08-31 の対照実験で不採用: v<4 +34%）。"""
    assert TacticsConfig().overtake_acc_clear_m == pytest.approx(0.0)


def test_knob_is_settable():
    """有効化できること。値は「寄り切った」と見なす横間隔[m]。"""
    cfg = TacticsConfig(overtake_acc_clear_m=1.2)
    assert cfg.overtake_acc_clear_m == pytest.approx(1.2)


def test_threshold_is_below_contact_distance():
    """⚠️ 物理の範囲（docs §4）: 実車の接触は中心間 ≈1.85 m、両車半幅の和は 1.30 m。
    「寄り切った」と見なす閾値は 1.30 以上・pass_clearance 1.7 以下が妥当な範囲。
    これを外れる値は設計として誤り（この試験は範囲の記録が目的）。"""
    cfg = TacticsConfig()
    assert cfg.lane_min_clearance == pytest.approx(1.30)
    assert cfg.pass_clearance == pytest.approx(1.7)
