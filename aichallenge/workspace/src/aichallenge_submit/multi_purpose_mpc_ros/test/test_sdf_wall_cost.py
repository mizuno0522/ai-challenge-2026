"""M1: SDF 壁コストの距離場（2026-08-29）。

【なぜ試験で固定するか】距離場は**索引の向きを1つ間違えても「それらしい数字」が出る**
（行が上下反転・原点の符号・解像度の掛け忘れ）。走らせても壁コストが少し変な方向へ
効くだけで、気づけない。既知の格子で**具体的な距離**を照合しておく。
⚠️ 占有格子の規約: `Map.data` は **1=free / 0=occupied**、行は上下反転（画像座標）。
"""
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig, ReferenceArrays, \
    _NearestWaypointGrid


def _solver():
    n = 20
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    ref = ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(),
                          np.full(n, 3.0), np.full(n, -3.0),
                          _NearestWaypointGrid(x, z, 0.25))
    return MPPI(MPPIConfig(), ref)


def test_distance_field_matches_a_known_grid():
    """5x5・中央だけ占有・解像度 0.5m。中央からの距離が幾何どおりか。"""
    m = np.ones((5, 5), dtype=np.uint8)     # 1=free
    m[2, 2] = 0                              # 中央だけ占有
    s = _solver()
    info = s.set_sdf(m, resolution=0.5, origin_x=0.0, origin_y=0.0)
    assert info["shape"] == (5, 5)
    # 画像座標: 行 r は上から。原点(0,0) は**左下**なので、行 r=2 は y=(5-1-2)*0.5=1.0
    # 占有セルの中心 (x, y) = (2*0.5, 1.0) = (1.0, 1.0)
    d0 = s._sdf_at(np.array([1.0]), np.array([1.0]))
    assert d0[0] == pytest.approx(0.0, abs=1e-6), "占有セルの距離が 0 でない"
    # 隣のセル（0.5m 右）
    d1 = s._sdf_at(np.array([1.5]), np.array([1.0]))
    assert d1[0] == pytest.approx(0.5, abs=1e-6), f"隣接セルが {d1[0]}（0.5 を期待）"
    # 斜め隣（√2 × 0.5）
    d2 = s._sdf_at(np.array([1.5]), np.array([1.5]))
    assert d2[0] == pytest.approx(0.5 * np.sqrt(2), abs=1e-6)


def test_outside_the_grid_is_treated_as_wall():
    """格子の外は 0（＝壁）。外へ出る解を安く見せない。"""
    m = np.ones((5, 5), dtype=np.uint8); m[2, 2] = 0
    s = _solver()
    s.set_sdf(m, 0.5, 0.0, 0.0)
    d = s._sdf_at(np.array([-10.0, 100.0]), np.array([0.0, 0.0]))
    assert (d == 0.0).all(), "格子外が壁扱いになっていない"


def test_w_sdf_on_by_default_t8():
    """★T8（2026-08-29）で既定 ON: w 400・margin 1.3（混成 ABBA でピン帯秒 −86%・総秒不増）。
    margin 0.9 は線の p10 より内側で発火 0-2.6%＝不活性だった（analysis §11.4-11.5）。"""
    assert MPPIConfig().w_sdf == pytest.approx(400.0)
    assert MPPIConfig().sdf_margin == pytest.approx(1.3)




    assert MPPIConfig().sdf_disc_r == pytest.approx(0.56)


def test_sdf_is_none_until_set():
    """`set_sdf` を呼ぶまでは None＝壁コストの枝に入らない（宿主が渡し忘れても落ちない）。"""
    assert _solver()._sdf is None
