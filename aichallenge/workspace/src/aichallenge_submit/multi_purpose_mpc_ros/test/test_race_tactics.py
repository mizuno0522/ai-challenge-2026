"""Unit tests for race_tactics pure helpers (no rclpy, no reference path)."""

from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig, required_offset


def _sep(lat, side, need):
    """自車が side*need に、相手が lat に居るときの実際の横間隔[m]。"""
    return abs(side * need - lat)


def test_rival_on_the_line_needs_the_full_clearance():
    cfg = TacticsConfig()
    for side in (1.0, -1.0):
        assert required_offset(0.0, side, cfg) == cfg.pass_clearance


def test_rival_displaced_away_from_the_pass_side_reduces_the_shift():
    # 相手が左 0.8m に居て右から抜く。相手が既に逃げているぶんだけ要求は減る。
    # ここが逆だったせいで need=2.5m となり、走路の余裕 2.15m を超えて
    # 追い越しが一度も始動しなかった。
    cfg = TacticsConfig()
    need = required_offset(0.8, -1.0, cfg)
    assert need < cfg.pass_clearance
    assert _sep(0.8, -1.0, need) >= cfg.pass_clearance - 1e-9
    # 左右対称であること
    assert required_offset(-0.8, 1.0, cfg) == need


def test_rival_displaced_onto_the_pass_side_increases_the_shift():
    # 相手が左 0.8m に居て、それでも左から抜く（反対側が壁などで狭いとき）。
    cfg = TacticsConfig()
    need = required_offset(0.8, 1.0, cfg)
    assert need == cfg.pass_clearance + 0.8
    assert _sep(0.8, 1.0, need) >= cfg.pass_clearance - 1e-9


def test_clearance_is_actually_achieved_across_the_range():
    """どの相手位置・どちらの側でも、上下限に当たらない限り間隔を満たす。"""
    cfg = TacticsConfig()
    for lat10 in range(-25, 26):
        lat = lat10 / 10.0
        for side in (1.0, -1.0):
            need = required_offset(lat, side, cfg)
            assert cfg.offset_min <= need <= cfg.max_offset
            # max_offset で頭打ちになった場合だけは間隔を満たせない
            raw = (cfg.pass_clearance - abs(lat) if lat * side < 0
                   else cfg.pass_clearance + abs(lat))
            if cfg.offset_min <= raw <= cfg.max_offset:
                assert _sep(lat, side, need) >= cfg.pass_clearance - 1e-9


def test_offset_min_floor_still_applies():
    # 相手が大きく逃げていれば計算上の要求は 0 以下になるが、
    # 「別のラインに乗る」ために最低 offset_min は出す。
    cfg = TacticsConfig()
    assert required_offset(3.0, -1.0, cfg) == cfg.offset_min
