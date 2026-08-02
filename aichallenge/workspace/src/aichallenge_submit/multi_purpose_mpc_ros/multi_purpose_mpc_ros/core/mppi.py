"""Sampling-based (MPPI) path-tracking controller.

なぜ OSQP の MPC と別に用意するのか
-----------------------------------
既存の `MPC` は弧長でパラメータ化した spatial bicycle model を**硬い制約付き QP** で解く。
この形には追い越しに致命的な性質が3つある。

1. 実行不能になりうる。走路が狭まると OSQP が解けず、`MPC.get_control()` は安全マージンを
   5段階で削って解き直す。本番ログでは1レースに26回（うち13回が段階4/5）発火していた。
2. 後退できない。状態が弧長で進むことを前提にしているため、脱出は制御器の外の
   オーバーライドとして書くしかない。
3. 他車を表現できない。回避は「参照経路を横にずらす」という外部からの指令でしか行えず、
   その指令が実際に走られるかは QP の都合次第だった。

MPPI はコストを最小化するサンプルを選ぶだけなので、実行不能状態が存在しない。壁も他車も
「近づくと高い」コストとして同じ土俵に載る。狭いところは「入れない」ではなく「高い」になる。

計算量
------
ソルバを呼ばず、K本のロールアウトを numpy で一括前進させるだけ。参照経路への最近傍探索は
静的な格子ルックアップ（`_NearestWaypointGrid`）で O(1) にしてあるので、支配的なのは
K*N の状態更新になる。実測値は `scripts/bench_mppi.py` を参照。

規約
----
- 状態 [x, y, psi, v]、入力 [delta, v_cmd]。
- 比例スロットル: a = clip(throttle_kp * (v_cmd - v), a_min, a_max)。
  加速度を直接サンプリングすると「叩きつけ→コーナーで空転」になるため。
- 横偏差 cte は参照経路の左を正とする（`spatial_bicycle_models.t2s` と同符号）。
"""

from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np


def _wrap_to_pi(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


@dataclass
class MPPIConfig:
    # --- 探索 ---
    num_samples: int = 256      # K
    horizon: int = 33           # N
    rollout_dt: float = 0.08    # [s] N*dt = 2.6s 先読み
    temperature: float = 55.0   # λ。大きいほど平均的で滑らか
    sigma_steer: float = 0.055  # [rad]
    sigma_vcmd: float = 1.5     # [m/s]
    steer_knots: int = 8        # 操舵列を少数ノットの線形補間で表現（高周波を探索から排除）
    smooth_window: int = 5      # Savitzky-Golay 相当の時間方向平滑（0/1/2 で無効）
    # 【LP-MPPI・2026-08-02】サンプリングしたノイズを**ロールアウト前に**低域通過させる
    # (arXiv:2503.11717)。ノット方式(steer_knots)も高周波を排除するが、論文は
    # 「間接的で粗い周波数制御」と評価しており、通過帯域内まで歪める。LP は帯域内を
    # 一様にサンプリングしたまま高周波だけ落とすので探索効率が落ちない。
    # また「重み付けの**後**に平滑化する」方式(smooth_window)は先行研究で性能が
    # 悪化したと明記されている＝順序が本質。F1TENTH で 30秒あたり 0.115秒短縮、
    # ジッタ大幅減、計算増は +2.4% と報告。
    # 0 で無効。ノイズ列の実効サンプリング周波数は 1/rollout_dt（既定 12.5Hz）。
    lp_cutoff_hz: float = 0.0
    lp_order: int = 2

    # --- 車両 ---
    length: float = 1.087
    delta_max: float = np.deg2rad(32.0)
    a_min: float = -3.0
    a_max: float = 1.5
    throttle_kp: float = 5.0

    # --- 速度目標 ---
    v_max: float = 35.0 / 3.6
    ay_max: float = 11.5        # コーナー目標 v = sqrt(ay_max / kappa)
    v_min_corner: float = 2.5

    # --- コスト重み ---
    w_cte: float = 3.0
    w_head: float = 20.0
    w_speed: float = 6.0
    w_prog: float = 1.0
    w_bound: float = 400.0
    w_obs: float = 800.0
    w_dsteer: float = 30.0
    w_steer: float = 40.0
    w_wall: float = 200.0
    w_terminal: float = 3.0

    # --- 幾何 ---
    track_bound_clearance: float = 0.85   # 自車半幅 0.725 + 余白
    bound_floor: float = 0.30             # 狭所でこれ以下には縮めない
    wall_influence: float = 1.5           # [m] 壁バリアが立ち上がる距離
    r_safe_lon: float = 2.6               # 他車の楕円安全域（進行方向）
    r_safe_lat: float = 1.8               # 同（横方向）
    obs_pred_lat_tau: float = 0.5         # [s] 他車横速度を予測に残す時定数

    seed: int = 0


class _NearestWaypointGrid:
    """(x, y) から最近傍 waypoint 番号を O(1) で引く静的ルックアップ。

    ロールアウトは K*N 点あり、素直に全 waypoint との距離を取ると K*N*M 回の計算になる
    （256*33*576 ≒ 490万）。経路も地図も静的なので、一度だけ格子を焼いておけば
    整数インデックス2回で済む。範囲外は端に丸める（コース外へ飛んだサンプルは
    どのみち境界コストで棄却される）。
    """

    def __init__(self, wp_x: np.ndarray, wp_y: np.ndarray, resolution: float = 0.25,
                 pad: float = 12.0):
        self.res = float(resolution)
        self.x0 = float(wp_x.min() - pad)
        self.y0 = float(wp_y.min() - pad)
        nx = int(np.ceil((wp_x.max() + pad - self.x0) / self.res)) + 1
        ny = int(np.ceil((wp_y.max() + pad - self.y0) / self.res)) + 1
        self.nx, self.ny = nx, ny

        gx = self.x0 + np.arange(nx) * self.res
        gy = self.y0 + np.arange(ny) * self.res
        # 行ごとに処理してピークメモリを抑える（全体を一度に作ると ny*nx*M になる）。
        idx = np.empty((ny, nx), dtype=np.int32)
        for j in range(ny):
            d2 = (gx[:, None] - wp_x[None, :]) ** 2 + (gy[j] - wp_y[None, :]) ** 2
            idx[j] = np.argmin(d2, axis=1)
        self.idx = idx

    def query(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        ix = np.clip(((x - self.x0) / self.res).astype(np.int32), 0, self.nx - 1)
        iy = np.clip(((y - self.y0) / self.res).astype(np.int32), 0, self.ny - 1)
        return self.idx[iy, ix]


@dataclass
class ReferenceArrays:
    """MPPI が使う参照経路。ReferencePath からこの形に落としてから渡す。"""
    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    kappa: np.ndarray
    s: np.ndarray          # 累積弧長
    ub: np.ndarray         # 参照線から左の空き [m]（正）
    lb: np.ndarray         # 参照線から右の空き [m]（負）
    grid: _NearestWaypointGrid = field(default=None)  # type: ignore

    @staticmethod
    def from_reference_path(ref_path, grid_resolution: float = 0.25) -> "ReferenceArrays":
        wps = ref_path.waypoints
        x = np.array([w.x for w in wps], dtype=float)
        y = np.array([w.y for w in wps], dtype=float)
        psi = np.array([w.psi for w in wps], dtype=float)
        kappa = np.array([w.kappa for w in wps], dtype=float)
        ub = np.array([w.ub for w in wps], dtype=float)
        lb = np.array([w.lb for w in wps], dtype=float)
        ds = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
        s = np.concatenate([[0.0], np.cumsum(ds)[:-1]])
        return ReferenceArrays(x, y, psi, kappa, s, ub, lb,
                               _NearestWaypointGrid(x, y, grid_resolution))


class MPPI:
    def __init__(self, cfg: MPPIConfig, ref: ReferenceArrays):
        self.cfg = cfg
        self.ref = ref
        self._rng = np.random.default_rng(cfg.seed)
        # ノミナル制御列（warm start）。[N, 2] = [delta, v_cmd]
        self.u_nom = np.zeros((cfg.horizon, 2))
        self.u_nom[:, 1] = cfg.v_max
        self._total_s = float(ref.s[-1] + (ref.s[1] - ref.s[0]))

        # 入力リフティング用の補間行列。ノットのみサンプリングして N 点へ展開する。
        if cfg.steer_knots and cfg.steer_knots >= 2:
            knots = np.linspace(0, cfg.horizon - 1, cfg.steer_knots)
            t = np.arange(cfg.horizon)
            B = np.zeros((cfg.horizon, cfg.steer_knots))
            for k in range(cfg.steer_knots):
                col = np.zeros(cfg.steer_knots)
                col[k] = 1.0
                B[:, k] = np.interp(t, knots, col)
            self._lift = B
        else:
            self._lift = None

        # LP-MPPI のフィルタ。ノイズ列の実効サンプリング周波数は 1/rollout_dt。
        self._sos = None
        if cfg.lp_cutoff_hz and cfg.lp_cutoff_hz > 0.0:
            from scipy.signal import butter
            fs = 1.0 / max(cfg.rollout_dt, 1e-6)
            wn = min(0.99, 2.0 * cfg.lp_cutoff_hz / fs)   # ナイキストで正規化
            self._sos = butter(cfg.lp_order, wn, btype="low", output="sos")

        # コーナー目標速度（参照曲率から）。毎tick計算しても良いが静的なので焼いておく。
        self.v_target_ref = np.clip(
            np.sqrt(cfg.ay_max / np.maximum(np.abs(ref.kappa), 1e-4)),
            cfg.v_min_corner, cfg.v_max)

    # ------------------------------------------------------------------
    def _lowpass(self, eps: np.ndarray) -> np.ndarray:
        """ノイズ列を時間方向に低域通過させる（LP-MPPI）。フィルタは起動時に1回作る。"""
        if self._sos is None:
            return eps
        from scipy.signal import sosfiltfilt
        # 零位相にするため双方向にかける（片方向だと遅れがそのまま探索の偏りになる）
        return sosfiltfilt(self._sos, eps, axis=-1)

    def _sample(self) -> np.ndarray:
        """[K, N, 2] の制御サンプルを作る。操舵はノット空間で引いてから展開する。"""
        cfg = self.cfg
        K, N = cfg.num_samples, cfg.horizon
        if self._lift is not None:
            eps_knot = self._rng.normal(0.0, cfg.sigma_steer, size=(K, cfg.steer_knots))
            d_steer = eps_knot @ self._lift.T                      # [K, N]
        else:
            d_steer = self._rng.normal(0.0, cfg.sigma_steer, size=(K, N))
        d_v = self._rng.normal(0.0, cfg.sigma_vcmd, size=(K, N))
        # ロールアウト前にフィルタする。ここが LP-MPPI の要点で、
        # 平滑化を後段(smooth_window)に置くのとは別物。
        d_steer = self._lowpass(d_steer)
        d_v = self._lowpass(d_v)
        u = np.empty((K, N, 2))
        u[:, :, 0] = np.clip(self.u_nom[None, :, 0] + d_steer, -cfg.delta_max, cfg.delta_max)
        u[:, :, 1] = np.clip(self.u_nom[None, :, 1] + d_v, 0.0, cfg.v_max)
        return u

    def _rollout(self, state: np.ndarray, u: np.ndarray):
        """運動学自転車モデルで K 本を一括前進。戻り値は [K, N] の軌跡。"""
        cfg = self.cfg
        K, N = u.shape[0], u.shape[1]
        x = np.full(K, state[0]); y = np.full(K, state[1])
        psi = np.full(K, state[2]); v = np.full(K, state[3])
        dt = cfg.rollout_dt

        X = np.empty((K, N)); Y = np.empty((K, N))
        PSI = np.empty((K, N)); V = np.empty((K, N))
        for n in range(N):
            delta = u[:, n, 0]
            a = np.clip(cfg.throttle_kp * (u[:, n, 1] - v), cfg.a_min, cfg.a_max)
            v = np.maximum(0.0, v + a * dt)
            psi = psi + v * np.tan(delta) / cfg.length * dt
            x = x + v * np.cos(psi) * dt
            y = y + v * np.sin(psi) * dt
            X[:, n] = x; Y[:, n] = y; PSI[:, n] = psi; V[:, n] = v
        return X, Y, PSI, V

    def _cost(self, X, Y, PSI, V, u, obstacles,
              lateral_offset: float = 0.0, speed_cap: float = float("inf")) -> np.ndarray:
        cfg, ref = self.cfg, self.ref
        K, N = X.shape

        wp = ref.grid.query(X.ravel(), Y.ravel())          # [K*N]
        rx = ref.x[wp].reshape(K, N); ry = ref.y[wp].reshape(K, N)
        rpsi = ref.psi[wp].reshape(K, N)
        rub = ref.ub[wp].reshape(K, N); rlb = ref.lb[wp].reshape(K, N)
        rs = ref.s[wp].reshape(K, N)

        # 参照線の左を正とする横偏差。spatial_bicycle_models.t2s と同符号。
        dx = X - rx; dy = Y - ry
        cte = np.cos(rpsi) * dy - np.sin(rpsi) * dx
        head = _wrap_to_pi(PSI - rpsi)

        # 【横シフトはコストのバイアスとして入れる・2026-08-01】
        # bt_navigator 方式は「参照経路そのものを横にずらして MPC に追わせる」もので、
        # 実測のオフセット実現率は +0.23＝指令の23%しか横に出なかった。QP の実行可能性や
        # コリドー中央目標との相殺で、経路をずらしても目標が動かないことがあるため。
        # ここでは経路は素のままにして、**追従したい横位置を cte - offset で動かす**。
        # サンプルの選抜はコストの大小だけで決まるので、指令が構造的に消える経路が無い。
        # 走路の外へ出る要求は下の w_bound / w_wall が同じ土俵で押し返す。
        cost = np.zeros(K)
        cost += cfg.w_cte * np.sum((cte - lateral_offset) ** 2, axis=1)
        cost += cfg.w_head * np.sum(head ** 2, axis=1)

        # 車間追従(ACC)の速度上限。前走車に合わせて落とすのはここだけで行い、
        # 単独走行では speed_cap=inf なのでソロ挙動と完全に一致する。
        v_tgt = np.minimum(self.v_target_ref[wp].reshape(K, N), speed_cap)
        cost += cfg.w_speed * np.sum((V - v_tgt) ** 2, axis=1)

        # 進捗報酬。終端の弧長を減算する。周回の折り返しをまたぐと巨大な負値になるので、
        # 現在地からの前進量として扱い、半周を超える差は折り返しとみなして補正する。
        ds = rs[:, -1] - rs[:, 0]
        ds = np.where(ds < -self._total_s / 2.0, ds + self._total_s, ds)
        cost -= cfg.w_prog * ds

        # 走路境界。定数の半幅ではなく実測の左右非対称な空きを使う。
        # 参照線が壁に近い区間で ub - clearance が負になるので床止めする。
        ub_eff = np.maximum(rub - cfg.track_bound_clearance, cfg.bound_floor)
        lb_eff = np.minimum(rlb + cfg.track_bound_clearance, -cfg.bound_floor)
        over = np.maximum(0.0, cte - ub_eff) + np.maximum(0.0, lb_eff - cte)
        cost += cfg.w_bound * np.sum(over ** 2, axis=1)

        # 壁近接バリア。許容量を超える前から立ち上がるので、他車回避が狭い側へ
        # 寄るのを止められる。走路が広い区間では厳密に 0＝単独走行に無影響。
        if cfg.w_wall > 0.0:
            room_l = np.maximum(0.0, ub_eff - cte)
            room_r = np.maximum(0.0, cte - lb_eff)
            near = (np.maximum(0.0, cfg.wall_influence - room_l) ** 2 +
                    np.maximum(0.0, cfg.wall_influence - room_r) ** 2)
            cost += cfg.w_wall * np.sum(near, axis=1)

        # 他車。経路フレームの楕円で見る。等方円だと横に大きすぎ、実際には安全な
        # 並走を脅威と誤認して壁側へ逃げる圧力になる。
        if obstacles is not None and len(obstacles):
            t = (np.arange(N) + 1) * cfg.rollout_dt
            for ox, oy, ovx, ovy in obstacles:
                # 横速度は時定数で頭打ちにする（旋回中の他車が走路を斜めに横断する幻を防ぐ）
                lat_scale = cfg.obs_pred_lat_tau * (1.0 - np.exp(-t / cfg.obs_pred_lat_tau))
                px = ox + ovx * t
                py = oy + ovy * lat_scale
                ddx = X - px[None, :]; ddy = Y - py[None, :]
                # 他車位置の参照方位で縦横に分解する
                c, s_ = np.cos(rpsi), np.sin(rpsi)
                lon = c * ddx + s_ * ddy
                lat = -s_ * ddx + c * ddy
                d = np.sqrt((lon / cfg.r_safe_lon) ** 2 + (lat / cfg.r_safe_lat) ** 2)
                cost += cfg.w_obs * np.sum(np.maximum(0.0, 1.0 - d) ** 2, axis=1)

        # 入力の正則化。直線で舵を 0 に引き戻し、低速でコストが操舵に平坦になって
        # ノミナル列がランダムウォークするのを防ぐ。
        dsteer = np.diff(u[:, :, 0], axis=1, prepend=u[:, :1, 0])
        cost += cfg.w_dsteer * np.sum(dsteer ** 2, axis=1)
        cost += cfg.w_steer * np.sum(u[:, :, 0] ** 2, axis=1)

        # 終端の整列。位置は合っているが横を向いている解を許さない。
        cost += cfg.w_terminal * (cfg.w_cte * (cte[:, -1] - lateral_offset) ** 2
                                  + cfg.w_head * head[:, -1] ** 2)
        return cost

    # ------------------------------------------------------------------
    def solve(self, state, obstacles=None, lateral_offset: float = 0.0,
              speed_cap: float = float("inf")) -> Tuple[float, float, np.ndarray]:
        """1周期ぶん解く。

        :param state: [x, y, psi, v]
        :param obstacles: [(x, y, vx, vy), ...] 他車。None で単独走行。
        :param lateral_offset: 追従したい横位置[m]（参照線の左が正）。追い越しの横シフト。
        :param speed_cap: 車間追従(ACC)の速度上限[m/s]。inf で無制限＝ソロ挙動。
        :return: (steer[rad], accel[m/s^2], 予測軌跡[N,2])
        """
        cfg = self.cfg
        state = np.asarray(state, dtype=float)
        u = self._sample()
        X, Y, PSI, V = self._rollout(state, u)
        cost = self._cost(X, Y, PSI, V, u, obstacles, lateral_offset, speed_cap)

        # 重み付き平均。最小コストを引いてから exp するのは数値安定のため。
        w = np.exp(-(cost - cost.min()) / cfg.temperature)
        w /= w.sum()
        self.u_nom = np.einsum('k,knm->nm', w, u)

        # 時間方向の平滑。K本平均に残る高周波ジッタを落とす。
        if cfg.smooth_window and cfg.smooth_window >= 3:
            k = np.ones(cfg.smooth_window) / cfg.smooth_window
            for j in range(2):
                self.u_nom[:, j] = np.convolve(
                    np.pad(self.u_nom[:, j], (cfg.smooth_window // 2,), mode='edge'),
                    k, mode='valid')[:cfg.horizon]

        steer = float(np.clip(self.u_nom[0, 0], -cfg.delta_max, cfg.delta_max))
        accel = float(np.clip(cfg.throttle_kp * (self.u_nom[0, 1] - state[3]),
                              cfg.a_min, cfg.a_max))

        # warm start: 1ステップ進めて末尾を複製する
        best = np.argmin(cost)
        pred = np.stack([X[best], Y[best]], axis=1)
        self.u_nom = np.vstack([self.u_nom[1:], self.u_nom[-1:]])
        return steer, accel, pred
