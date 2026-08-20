#!/usr/bin/env python3
"""「動いている相手を抜けるか」をシミュレータ抜きで測る（isolated overtake test）。

なぜ要るのか
------------
`mppi_isolated.py` は追従品質（cte/ジッタ）を、既存の閉塞試験は **停止した相手**の
通過を測る。w_obs=30000 はその停止車の通過試験だけで決めた値
（[[mppi_w_obs_was_an_order_too_small]]）。

しかし実レースの A/B で負けたのは **動いている相手** に対してで、症状は
「横位置は 2.09→2.85m と増えるのに追い越し成功率は 60%→17%」
（[[mppi_costs_progress_for_offset]]）＝**横へ出る代わりに前進を失っている**。

停止車と走行車では最適な重みが原理的に違う:

    停止車 … 減速しても相手は逃げないので、いつかは横へ出るしかない。
             ＝ w_obs を上げれば「早く横へ出る」に効く。
    走行車 … **減速すれば他車コストは永久に 0 になる**（追いつかないので
             ロールアウトが楕円に入らない）。対する咎めは w_speed だけ。
             ＝ w_obs を上げると「抜く」ではなく「引く」が最適解になりうる。

ここはその「引く」が起きているかを直接測る。相手は参照線上を等速で走り、
自車は本番と同じ RaceTactics + MPPI で追う（ノードの配線と同じ順序）。

使い方:
    python3 mppi_overtake_iso.py                       # 既定を複数地点で
    python3 mppi_overtake_iso.py --sweep w_obs 3000 10000 30000
    python3 mppi_overtake_iso.py --decompose           # コスト内訳を分類して出す
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_PKG))
from multi_purpose_mpc_ros.core.mppi import (            # noqa: E402
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)
from multi_purpose_mpc_ros.core.race_tactics import (    # noqa: E402
    RaceTactics, TacticsConfig)

# 【opt2 -> t48・2026-08-20】実機が走るのは t48。opt2 とは最大0.60mずれるので、
# ここが opt2 のままだと harness は走らない線の上で優劣を判定していた。
CSV = _PKG / "env/final_ver3/traj_mincurv_t48.csv"

# 実車の較正値（実ログ3本・R²0.99）。[[steer_wire_to_tire_is_half]]
WIRE_GAIN = 1.639        # 内部δ -> ワイヤ（mppi_controller が掛ける値）
REALIZE_RATIO = 0.515    # ワイヤ -> 実現タイヤ角
STEER_TAU = 0.25         # [s]

# 罰の実測（[[penalty_seconds_explain_the_race]]）: 速度制限 5.0km/h、1件の中央 6.3秒
PENALTY_SPEED = 5.0 / 3.6      # [m/s] = 1.389
PENALTY_SEC = 6.3              # [s] 1回の接触あたり
CONTACT_R = 0.906              # [m] 車体外接円 sqrt((L/2)^2+(W/2)^2)


_MAP_CACHE = {}


def _load_occupancy():
    """占有格子を読む。`aichallenge/utils/course_map.py` と同じ読み方。"""
    if "m" not in _MAP_CACHE:
        from PIL import Image
        img = np.array(Image.open(_PKG / "env/final_ver3/occupancy_grid_map.pgm"))
        res, org = None, []
        for ln in open(_PKG / "env/final_ver3/occupancy_grid_map.yaml"):
            if ln.startswith("resolution:"):
                res = float(ln.split(":")[1])
            if ln.startswith("- "):
                org.append(float(ln.strip("- ")))
        _MAP_CACHE["m"] = (img, res, org[0], org[1])
    return _MAP_CACHE["m"]


def corner_clearance(x: float, y: float, psi: float) -> float:
    """車体4隅から壁までの最小距離[m]。距離変換の格子引きなので O(1)。

    【中心からのレイ2本 -> 4隅・2026-08-21】従来の `free_distance` は中心から法線方向へ
    レイを飛ばすだけで、**ヨーが付いたときの隅の張り出しを見ない**
    （[[measure_body_corners_not_center]]）。ピアが実走で使っている指標も4隅なので、
    harness の数字を実車と突き合わせられるようにここを揃える。
    """
    if "dist" not in _MAP_CACHE:
        from scipy.ndimage import distance_transform_edt
        img, res, ox, oy = _load_occupancy()
        _MAP_CACHE["dist"] = (distance_transform_edt(img >= 100) * res, res, ox, oy,
                              img.shape[0], img.shape[1])
    D, res, ox, oy, H, W = _MAP_CACHE["dist"]
    c, sn = math.cos(psi), math.sin(psi)
    out = 9.0
    for dx, dy in ((1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)):
        px = x + dx * c - dy * sn
        py = y + dx * sn + dy * c
        j = min(max(int((px - ox) / res), 0), W - 1)
        r = min(max(H - 1 - int((py - oy) / res), 0), H - 1)
        out = min(out, float(D[r, j]))
    return out


def occupied(x: float, y: float) -> bool:
    """その座標が占有セル（＝壁の側）か。範囲外も占有扱い。"""
    img, res, ox, oy = _load_occupancy()
    H, W = img.shape
    j = int((x - ox) / res)
    r = H - 1 - int((y - oy) / res)
    if r < 0 or j < 0 or r >= H or j >= W:
        return True
    return img[r, j] < 100


def free_distance(x: float, y: float, psi: float, sign: float,
                  limit: float = 6.0) -> float:
    """(x,y) から法線方向へ飛ばして占有セルに当たるまでの距離[m]。"""
    nx, ny = -math.sin(psi) * sign, math.cos(psi) * sign
    d = 0.0
    while d < limit:
        d += 0.05
        if occupied(x + nx * d, y + ny * d):
            break
    return d


def load_ref(half_width: float = 0.0) -> ReferenceArrays:
    """列: s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2

    【既定を地図実測へ変更・2026-08-13】half_width>0 を渡すとその定数を使う（旧動作）。
    0（既定）なら**占有格子から左右非対称の実測値**を作る。ノードが実機でやっている
    ことと揃える。定数 3.0m のままだと、走路が狭い区間で harness が現実より
    甘くなり、**壁に当たる案を「当たらない」と評価してしまう**。
    ⚠️ 定数に戻すときは 2.2m 未満にしないこと。side_room < pass_clearance となり
       追い越しが一度も始動せず試験が空回りする。
    """
    raw = np.loadtxt(CSV, delimiter=",", skiprows=1)
    s, x, y, psi, kappa = raw[:, 0], raw[:, 1], raw[:, 2], raw[:, 3], raw[:, 4]
    if half_width > 0.0:
        ub = np.full_like(x, half_width)
        lb = np.full_like(x, -half_width)
    else:
        key = "bounds"
        if key not in _MAP_CACHE:
            ubs = np.array([free_distance(x[i], y[i], psi[i], +1.0)
                            for i in range(len(x))])
            lbs = np.array([free_distance(x[i], y[i], psi[i], -1.0)
                            for i in range(len(x))])
            _MAP_CACHE[key] = (ubs, -lbs)
        ub, lb = _MAP_CACHE[key]
    return ReferenceArrays(x, y, psi, kappa, s, ub, lb,
                           _NearestWaypointGrid(x, y, 0.25))


def _project(ref, x, y):
    wp = int(ref.grid.query(np.array([x]), np.array([y]))[0])
    dx, dy = x - ref.x[wp], y - ref.y[wp]
    lat = math.cos(ref.psi[wp]) * dy - math.sin(ref.psi[wp]) * dx
    return wp, float(ref.s[wp]), lat


class Rival:
    """参照線上を等速で走る相手。lat は線からの横位置[m]（左が正）で固定。"""

    def __init__(self, ref, s0: float, speed: float, lat: float = 0.0):
        self.ref, self.speed, self.lat = ref, speed, lat
        self.s = s0
        self._total = float(ref.s[-1] + (ref.s[1] - ref.s[0]))

    def _wp(self):
        return int(np.searchsorted(self.ref.s, self.s % self._total,
                                   side="right")) % len(self.ref.x)

    def step(self, dt):
        self.s = (self.s + self.speed * dt) % self._total

    def state(self):
        """(x, y, vx, vy) を返す。MPPI/Tactics が受け取る rivals の要素。"""
        i = self._wp()
        c, sn = math.cos(self.ref.psi[i]), math.sin(self.ref.psi[i])
        # 横位置は参照方位の法線方向（左が正）へずらす
        x = float(self.ref.x[i]) - sn * self.lat
        y = float(self.ref.y[i]) + c * self.lat
        return (x, y, self.speed * c, self.speed * sn)


def run_case(ref, cfg: MPPIConfig, tcfg: TacticsConfig, *, start_wp: int,
             gap0: float, v_rival: float, v_ego0: float = 7.0,
             rival_lat: float = 0.0, dt: float = 1.0 / 30.0,
             t_max: float = 25.0, plant_a_max: float = 0.55,
             half_width: float = 0.0, contact_r: float = CONTACT_R):
    """1回の遭遇を閉ループで回す。戻り値は遭遇単位の指標。

    判定は [[encounter_metric]] に合わせる：抜けたか・何秒で・その間どれだけ
    前へ進んだか。**「横に出られたか」だけを見ない**（それは A/B で改善しても
    成功率が落ちた量）。

    ⚠️ `plant_a_max` が要る理由。MPPI の `a_max=1.5` をそのまま車の加速に使うと
    **AWSIM の実測 0.36-0.58m/s²（[[stopping_costs_15_seconds]]）の約3倍**で走る。
    それだと「減速してもすぐ取り返せる」世界になり、実レースで負けた
    「横へ出る代わりに前進を失う」（[[mppi_costs_progress_for_offset]]）が
    **原理的に再現しない**。落とした速度が戻らない世界で測る。
    減速側 `a_min=-3.0` は据え置き（ブレーキは実際に効く）。
    """
    mppi = MPPI(cfg, ref)
    tactics = RaceTactics(tcfg)

    i0 = start_wp % len(ref.x)
    state = np.array([float(ref.x[i0]), float(ref.y[i0]),
                      float(ref.psi[i0]), v_ego0])
    rival = Rival(ref, float(ref.s[i0]) + gap0, v_rival, rival_lat)

    steps = int(t_max / dt)
    vs, gaps, lats = [], [], []
    passed_t = None
    engaged_ticks = 0
    dist = 0.0            # 実走距離。弧長は最近傍wpが飛ぶと壊れるので使わない
    n_contact = 0         # 壁接触の回数
    clr_series = []       # 走行中の余裕[m]（中心から左右へのレイの小さいほう）の系列
    penalty_sec = 0.0     # 罰として課された秒数の合計
    penalty_left = 0.0    # 残っている制限時間
    d_real = 0.0          # 実現タイヤ角[rad]。ケースごとに 0 から始める

    for k in range(steps):
        wp, _s_ego, ego_lat = _project(ref, state[0], state[1])
        cte = ego_lat
        head = (state[2] - ref.psi[wp] + math.pi) % (2 * math.pi) - math.pi
        rivals = [rival.state()]
        v_corner = float(mppi.v_target_ref[wp])

        cap, offset, _ = tactics.update(ref, state, cte, head, rivals, dt, v_corner)
        if tactics.state == RaceTactics.OVERTAKE:
            engaged_ticks += 1

        steer, accel, _ = mppi.solve(state, rivals, lateral_offset=offset,
                                     speed_cap=cap, steer0=d_real)

        # 【壁接触と罰の速度制限・2026-08-13】
        # レースを決めているのは罰秒（[[penalty_seconds_explain_the_race]]、
        # 6周完走32走行で総秒と r=0.915）。壁に触れると **5.0km/h(=1.39m/s)** へ
        # 制限され、実測の中央は1件6.3秒。これを入れないと harness は
        # 「レースを決める量」を一切見ないまま優劣を判定することになる。
        # ⚠️ 絶対値は較正していない（占有格子の膨張量が不明なので接触閾値は幾何から
        #    置いただけ）。**同じ条件で設定だけを振ったときの優劣**を見る道具で、
        #    罰秒の実測値を予測するものではない。harness 本来の思想と同じ。
        if penalty_left > 0.0:
            penalty_left -= dt
            v_cap = PENALTY_SPEED
        else:
            v_cap = float("inf")
        v = max(0.0, state[3] + min(accel, plant_a_max) * dt)
        v = min(v, v_cap)
        # 【アクチュエータを入れる・2026-08-20】実現タイヤ角 = 0.515*ワイヤ(t-0.25s)、
        # ワイヤ = steer*1.639。ここが素通しだったので、ノード側のゲイン取り違えが
        # 単体試験に現れなかった。[[steer_wire_to_tire_is_half]]
        d_tgt = REALIZE_RATIO * (steer * WIRE_GAIN)
        d_real = (d_tgt if STEER_TAU <= 0.0
                  else d_real + (d_tgt - d_real) * min(1.0, dt / STEER_TAU))
        psi = state[2] + v * math.tan(d_real) / cfg.length * dt
        state = np.array([state[0] + v * math.cos(psi) * dt,
                          state[1] + v * math.sin(psi) * dt, psi, v])
        rival.step(dt)
        dist += v * dt
        # 接触判定は車体の外接円（幾何: sqrt((L/2)^2+(W/2)^2)=0.906m）で見る。
        # 罰の最中は再判定しない（同じ接触を二重に数えないため）。
        # 【最小余裕も記録する・2026-08-21】接触は二値なので、機構が効いているのに
        # 接触に届かない改善（余裕が 0.9->1.4m になった等）を取り逃がす。
        clr_series.append(corner_clearance(state[0], state[1], state[2]))
        if penalty_left <= 0.0:
            if min(free_distance(state[0], state[1], state[2], +1.0, contact_r + 0.1),
                   free_distance(state[0], state[1], state[2], -1.0, contact_r + 0.1)) \
                    <= contact_r:
                n_contact += 1
                penalty_sec += PENALTY_SEC
                penalty_left = PENALTY_SEC

        # 縦の相対位置は**相手の車体フレーム**で測る。参照線の弧長差だと、
        # コースが自分自身に接近する区間で最近傍wpが飛んで符号ごと壊れる
        # （初版はこれで前進6.3mと209mが混在した）。
        rx, ry, rvx, rvy = rivals[0]
        rn = math.hypot(rvx, rvy)
        if rn < 1e-6:
            i = rival._wp()
            c, sn = math.cos(ref.psi[i]), math.sin(ref.psi[i])
        else:
            c, sn = rvx / rn, rvy / rn
        ds = c * (rx - state[0]) + sn * (ry - state[1])   # +なら相手が前
        vs.append(v); gaps.append(ds); lats.append(ego_lat)

        # 抜けた＝相手を finish_margin 以上後方に置いた
        if passed_t is None and ds <= -tcfg.finish_margin:
            passed_t = k * dt

    vs = np.array(vs); gaps = np.array(gaps); lats = np.array(lats)
    return dict(
        passed=passed_t is not None,
        pass_s=float(passed_t) if passed_t is not None else t_max,
        v_mean=float(np.mean(vs)),
        v_min=float(np.min(vs)),
        # 相手より遅く走った時間の割合＝「引いた」量。これが本命の指標。
        frac_slower=float(np.mean(vs < v_rival)),
        progress=float(dist),
        gap_min=float(np.min(gaps)),
        gap_end=float(gaps[-1]),
        lat_max=float(np.max(np.abs(lats))),
        # 走路外へ出た量。抜けても外に出ていたら実車では壁
        # 走路外の量。half_width=0（地図実測）のときは接触/罰のほうが直接的なので 0 を返す
        off_track=float(max(0.0, np.max(np.abs(lats)) - half_width)) if half_width > 0 else 0.0,
        contacts=int(n_contact),
        # 【最小値ひとつでなく分位で持つ・2026-08-21 ピアの実測を受けて】
        # ピアが実走6本で測ったところ、4隅から壁までの距離は**中央値が 1.43-1.61m と
        # 全走行ほぼ同じで弁別しない**。動くのは p10（最良0.92 対 最悪0.41）と
        # 「0.15m未満に居た時間」だった。最小値は極値なので1点の外れで動く。
        # ⚠️ ピアの「接触件数」は**標本間隔に依存**していた（同じ走行で stride 4 なら
        #    5件・stride 2 なら8件）。二値の件数は連続量に直すこと。
        clearance_min=float(min(clr_series)) if clr_series else 99.0,
        clearance_p10=float(np.percentile(clr_series, 10)) if clr_series else 99.0,
        clearance_p50=float(np.median(clr_series)) if clr_series else 99.0,
        tight_sec=float(dt * sum(1 for c in clr_series if c < 0.15)),
        penalty=float(penalty_sec),
        engaged=float(engaged_ticks / max(1, steps)),
    )


# ----------------------------------------------------------------------
# 既定シナリオ。1地点＝1標本にしないため、性格の違う開始地点を複数取る。
# ⚠️ [[two_car_harness_variance_invalidates_n1]] と同じ理由。ここは決定論だが、
#    「たまたまその地点で効く重み」を最適だと誤認する経路は残る。
#    相手の速度は 4.5-6.0m/s を主にする。上位チームの追走速度が 7.2-8.2、
#    先頭は 6.85 に制限される（[[gap_is_chasing_speed_not_pace]]）ので、
#    実レースで抜く相手はその辺りに居る。3.5 以下ばかりで測ると簡単すぎて
#    どの重みでも 8/8 通り、試験が判別力を持たない（初版がそうだった）。
# ⚠️【無効なシナリオを混ぜないこと・2026-08-12 に踏んだ】
#    開始 wp 120 / 280 / 380 は高曲率区間で、MPPI が 7.5m/s のままコーナーを
#    膨らんで参照線から **5m** 外れる（厳密な最短距離で確認済み。格子引きの誤りでは
#    ない）。これは他車回避ではなく清走のコーナリングの話で、
#    **本番の MPPI は追い越しコミットの数秒しか握らない**（清走は MPC）。
#    しかも戦術層は kappa>0.13 で追い越しを見送るので、この地点では本番なら
#    そもそも MPPI に渡らない。
#    実際 w_obs を 3000〜60000 と20倍振っても停止車シナリオの数値は**桁まで同一**＝
#    他車コストが一度も立っていない（相手の遥か外を通っている）。
#    これらを合計に入れると「走路外」も「抜き n/12」も MPPI の役目と無関係な量に
#    引きずられる。`valid=False` で合計から外す。
SCENARIOS = [
    dict(name="地点40・10m先/4.5",  start_wp=40,  gap0=10.0, v_rival=4.5),
    dict(name="地点40・6m先/5.5",   start_wp=40,  gap0=6.0,  v_rival=5.5),
    dict(name="地点200・10m先/4.5", start_wp=200, gap0=10.0, v_rival=4.5),
    dict(name="地点200・8m先/6.0",  start_wp=200, gap0=8.0,  v_rival=6.0),
    dict(name="左0.8m・8m先/4.5",   start_wp=40,  gap0=8.0,  v_rival=4.5,
         rival_lat=0.8),
    dict(name="右0.8m・8m先/4.5",   start_wp=200, gap0=8.0,  v_rival=4.5,
         rival_lat=-0.8),
    # 【遠方からの接近・2026-08-13 追加】初期車間が全部 6-10m だったので、
    # **旧 trigger_dist(14m) の内側から始まっており**、仕掛けを早める変更を
    # ハーネスが一切見られなかった（14->20 にしても数値が動かない）。
    # 速度を持ったまま接近して仕掛ける経路を測るにはこちらが要る。
    dict(name="遠方20m先/4.5",      start_wp=40,  gap0=20.0, v_rival=4.5),
    dict(name="遠方18m先/5.5",      start_wp=200, gap0=18.0, v_rival=5.5),
    dict(name="遠方22m先/5.0",      start_wp=40,  gap0=22.0, v_rival=5.0),
    dict(name="遠方18m・左0.8",     start_wp=200, gap0=18.0, v_rival=4.5,
         rival_lat=0.8),
    dict(name="[無効]地点380/4.5",  start_wp=380, gap0=10.0, v_rival=4.5,
         valid=False),
    dict(name="[無効]地点380/5.5",  start_wp=380, gap0=7.0,  v_rival=5.5,
         valid=False),
    dict(name="[無効]地点120/5.0",  start_wp=120, gap0=9.0,  v_rival=5.0,
         valid=False),
    dict(name="[無効]地点280/5.0",  start_wp=280, gap0=9.0,  v_rival=5.0,
         valid=False),
    dict(name="[無効]停止車12m",    start_wp=120, gap0=12.0, v_rival=0.0,
         valid=False),
    dict(name="[無効]停止車8m",     start_wp=280, gap0=8.0,  v_rival=0.0,
         valid=False),
]


def bench(label, ref, scenarios, seeds=2, tactics=None, **over):
    """tactics に dict を渡すと TacticsConfig の項目を差し替える
    （trigger_dist など戦術層の距離を振るため）。"""
    rows = []
    for sc in scenarios:
        rs = []
        kw = {k: v for k, v in sc.items() if k not in ("name", "valid")}
        tcfg = TacticsConfig(**(tactics or {}))
        for sd in range(seeds):
            cfg = MPPIConfig(seed=sd, **over)
            rs.append(run_case(ref, cfg, tcfg, **kw))
        # seed 間は中央値。passed だけは「両方抜けた」を要求せず多数決。
        agg = {k: float(np.median([r[k] for r in rs]))
               for k in rs[0] if k != "passed"}
        agg["passed"] = sum(r["passed"] for r in rs) >= (seeds + 1) // 2
        agg["name"] = sc["name"]
        agg["valid"] = sc.get("valid", True)
        rows.append(agg)

    valid = [r for r in rows if r["valid"]]
    n_pass = sum(r["passed"] for r in valid)
    print(f"\n=== {label} ===")
    print(f"{'シナリオ':20s} {'抜':2s} {'秒':>5s} {'前進m':>6s} "
          f"{'平均v':>5s} {'最低v':>5s} {'遅い%':>5s} {'横max':>5s} {'外':>4s}"
          f"{'接触':>4s} {'罰秒':>6s}")
    for r in rows:
        ps = f"{r['pass_s']:5.1f}" if r["passed"] else "  --"
        print(f"{r['name']:20s} {'○' if r['passed'] else '×':2s} {ps} "
              f"{r['progress']:6.1f} {r['v_mean']:5.2f} {r['v_min']:5.2f} "
              f"{100*r['frac_slower']:5.1f} {r['lat_max']:5.2f} "
              f"{r['off_track']:4.2f} {r['contacts']:3.0f} {r['penalty']:6.1f}")
    prog = float(np.mean([r["progress"] for r in valid]))
    slower = float(np.mean([r["frac_slower"] for r in valid]))
    off = float(np.mean([r["off_track"] for r in valid]))
    con = float(np.sum([r["contacts"] for r in valid]))
    pen = float(np.mean([r["penalty"] for r in valid]))
    print(f"{'合計(有効のみ)':20s} 抜き {n_pass}/{len(valid)}  平均前進 {prog:.1f}m  "
          f"相手より遅い時間 {100*slower:.1f}%  **接触計{con:.0f}回 罰秒平均{pen:.1f}**")
    return dict(n_pass=n_pass, n=len(valid), progress=prog,
                frac_slower=slower, off_track=off, contacts=con, penalty=pen)


def main():
    ap = argparse.ArgumentParser()
    # ⚠️【seeds=1 で「抜き」を比べてはいけない・2026-08-13 実測】
    # 同一構成でも seeds=1 と seeds=2 で抜きが 7/10 と 8/10 に振れる。
    # そのせいで「λ=200 が抜きを 7->8 に上げた」「side_room_m=25 は抜きを維持」と
    # 誤った結論を一度出した。2seed で取り直すと現行が最良で、どちらも改善では
    # なかった。抜き数は ±1 動くので、1本の差を効果と読まないこと。
    # 前進m / 遅い% / 接触 / 罰秒 は seeds=1 でも方向は概ね保たれるが、
    # **判定に使うなら 2 以上**。
    ap.add_argument("--seeds", type=int, default=2)
    # 【既定を 0 = 地図実測へ・2026-08-13】3.0 のままだと MPPI には「全周6m幅」を
    # 教えながら接触判定だけ実地図で行う **矛盾した世界** になり、接触が過剰に出る
    # （10シナリオ中9件が揃って1回接触＝判別力ゼロ、という形で表面化した）。
    ap.add_argument("--half-width", type=float, default=0.0,
                    help="0 で占有格子から実測（既定）。>0 でその定数半幅（旧動作）")
    ap.add_argument("--t-max", type=float, default=25.0)
    ap.add_argument("--plant-a-max", type=float, default=0.55,
                    help="車側の加速上限[m/s^2]。AWSIM実測 0.36-0.58")
    ap.add_argument("--sweep", nargs="+", default=None,
                    help="<param> <値...> の形で MPPIConfig の1つを振る")
    ap.add_argument("--tsweep", nargs="+", default=None,
                    help="<TacticsConfig の項目> <値...> を振る（例: --tsweep side_room_m 15 25 40）")
    ap.add_argument("--trigger-ab", action="store_true",
                    help="仕掛ける車間を旧(14/18/20)と新(20/24/28)で比べる")
    args = ap.parse_args()

    if args.seeds < 2:
        print("⚠️ seeds=1 では『抜き』の比較は無効（同一構成でも ±1 動く）。"
              "方向を素早く見る用途に限ること。")
    ref = load_ref(args.half_width)
    for sc in SCENARIOS:
        sc.setdefault("t_max", args.t_max)
        sc.setdefault("plant_a_max", args.plant_a_max)
        sc.setdefault("half_width", args.half_width)

    if args.tsweep:
        name, vals = args.tsweep[0], [float(v) for v in args.tsweep[1:]]
        out = [("基準", bench("基準", ref, SCENARIOS, args.seeds))]
        for v in vals:
            out.append((f"{name}={v:g}",
                        bench(f"{name}={v:g}", ref, SCENARIOS, args.seeds,
                              tactics={name: v})))
        print("\n--- まとめ ---")
        for lab, r in out:
            print(f"{lab:20s} 抜き {r['n_pass']}/{r['n']}  前進 {r['progress']:5.1f}m  "
                  f"遅い {100*r['frac_slower']:4.1f}%  接触{r['contacts']:.0f}回 "
                  f"罰{r['penalty']:.1f}s")
        return

    if args.trigger_ab:
        # 【2x2で切る】「仕掛ける距離」と「OVERTAKE中もACCを残すか」は交互作用が
        # ある（早く仕掛けるほど ACC の無い区間が長くなる）。片方だけ振ると
        # 交互作用が主効果に化けるので、4条件とも取る。
        # 大小関係 lookahead > stalk_dist > trigger_dist は必ず保つ。
        far = dict(trigger_dist=20.0, stalk_dist=24.0, lookahead=28.0)
        out = []
        for lab, tac in (
                ("旧14m・ACC無し(従来)", dict(overtake_acc_until_clear=False)),
                ("旧14m・ACC維持", dict(overtake_acc_until_clear=True)),
                ("新20m・ACC無し", dict(overtake_acc_until_clear=False, **far)),
                ("新20m・ACC維持", dict(overtake_acc_until_clear=True, **far))):
            out.append((lab, bench(lab, ref, SCENARIOS, args.seeds, tactics=tac)))
        print("\n--- まとめ ---")
        for lab, r in out:
            print(f"{lab:22s} 抜き {r['n_pass']}/{r['n']}  前進 {r['progress']:5.1f}m  "
                  f"遅い {100*r['frac_slower']:4.1f}%  走路外 {r['off_track']:.2f}m")
        return

    if args.sweep:
        name, vals = args.sweep[0], [float(v) for v in args.sweep[1:]]
        base = bench("基準", ref, SCENARIOS, args.seeds)
        out = [("基準", base)]
        for v in vals:
            out.append((f"{name}={v:g}",
                        bench(f"{name}={v:g}", ref, SCENARIOS, args.seeds,
                              **{name: v})))
        print("\n--- まとめ ---")
        for lab, r in out:
            print(f"{lab:20s} 抜き {r['n_pass']}/{r['n']}  "
                  f"前進 {r['progress']:5.1f}m  遅い {100*r['frac_slower']:4.1f}%")
    else:
        bench("基準（現行の重み）", ref, SCENARIOS, args.seeds)


if __name__ == "__main__":
    main()
