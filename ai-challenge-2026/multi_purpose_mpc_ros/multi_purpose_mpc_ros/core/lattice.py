"""Frenet 状態格子の Path Planner コア（ROS 非依存）。

設計の根拠は docs/lattice_planner_design.md。要点だけ再掲する。

なぜ「オフセット量」ではなく「経路」を出すのか
----------------------------------------------
従来は bt_navigator が横オフセットというスカラー1個を決め、追従器がそれを実行できるか
に全依存していた。MPC では指令の 23% しか実現しない（コリドー中央を追う構造のため）。
Pure Pursuit に**完成した経路**を渡すと実現率は +0.95 になる。差はここにある。

なぜ「現在状態から生やす」のか
------------------------------
候補は (s, d, ḋ) を境界条件に持つ5次多項式で、車がいま居る点から始まる。固定の
CSV 線を渡す方式だと、車がその線の上に居ないときに追従器の初期値制約と衝突する
（MPC で実測: 壁ペナルティ 4→19件）。

⚠️ 候補は確定したら世界座標で保持すること
------------------------------------------
毎tick「いまの横位置」から生やし直すと、車は常に自分の経路の始点に居ることになり、
**横方向の目標が永久に後退して横へ動く必要が生じない**。2026-08-01 に実測した
（ego_lat が -1.5〜+2.7 と揺れるだけで目標 1.80m へ寄らなかった）。
再計画は「候補が無い/実行不能になった/完了した/ヒステリシス時間が過ぎた」ときだけ。
"""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class LatticeConfig:
    # --- 候補 ---
    # 横終端。参照線からの最終的な横位置[m]（左が正）。
    lateral_targets: Tuple[float, ...] = (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)
    # マニューバ長[m]。短いほど速く寄れるが操舵レートを食う。
    maneuver_lengths: Tuple[float, ...] = (15.0, 25.0, 35.0)
    n_samples: int = 40            # 1候補あたりの評価点数

    # --- 実行可能性の足切り ---
    # 【これが今まで一度も無かった】幾何的になめらかでも車が追えるとは限らない。
    # 今日いちばん効いた改善が steer_rate_max 0.7→0.90（レース合計 -35秒）で、
    # 律速は曲率ではなく舵の切り返し速度だった。実効上限は gain で割った値。
    steer_rate_max: float = 0.90
    steer_gain: float = 1.639
    wheel_base: float = 1.087
    # 走路の許容幅からこれだけ内側に留める[m]（自車半幅0.725 + 余白）
    wall_clearance: float = 0.85

    # --- 評価 ---
    w_progress: float = 1.0        # 終端弧長（減算）
    w_obstacle: float = 800.0      # 他車。全台を経路フレームの楕円で見る
    w_wall: float = 200.0          # 壁バリア（許容量を超える前から立ち上げる）
    w_jerk: float = 0.5            # 横ジャーク（追従できる滑らかさ）
    w_offset: float = 2.0          # 参照線からの逸脱（清走ではラインに戻る）
    w_switch: float = 30.0         # 前回選んだ候補からの乗り換えペナルティ（点滅防止）
    r_safe_lon: float = 2.6        # 他車の楕円（進行方向）。等方円だと横を過大に見る
    r_safe_lat: float = 1.8        # 同（横方向）
    wall_influence: float = 1.5    # [m] 壁からこの距離以内でバリアが立ち上がる

    # --- 再計画 ---
    replan_hold_sec: float = 1.0   # 確定した候補を最低これだけ保持する


@dataclass
class Candidate:
    d1: float                      # 横終端[m]
    length: float                  # マニューバ長[m]
    s: np.ndarray                  # 相対弧長 [n]
    d: np.ndarray                  # 横偏差 [n]
    kappa_extra: np.ndarray        # このプロファイルが要求する追加曲率 [n]
    max_steer_rate: float          # 要求する最大操舵レート[rad/s]
    feasible: bool = True
    cost: float = float("inf")
    reason: str = ""               # 棄却理由（切り分け用に必ず残す）


def quintic(d0: float, dd0: float, d1: float, t: np.ndarray) -> Tuple[np.ndarray, ...]:
    """d(0)=d0, d'(0)=dd0, d''(0)=0, d(1)=d1, d'(1)=d''(1)=0 を満たす5次多項式。

    t は 0..1 の正規化弧長。戻り値は (d, d', d'', d''')（t に関する微分）。

    5次にする理由は「滑らかさ」ではなく**現在状態に接続できること**。
    従来のコサインブレンドは d'(0)=0 固定で、しかも端点で曲率が跳ぶ
    （h''(0)=+pi^2/2）。曲率の跳びは操舵角の跳びで、要求レートは原理的に無限大に
    なる。実効 0.549rad/s しかない我々には致命的だった。
    """
    a0, a1, a2 = d0, dd0, 0.0
    # 残り3係数は終端条件から解ける（線形3元）
    r0 = d1 - (a0 + a1 + a2)
    r1 = 0.0 - (a1 + 2.0 * a2)
    r2 = 0.0 - (2.0 * a2)
    m = np.array([[1.0, 1.0, 1.0], [3.0, 4.0, 5.0], [6.0, 12.0, 20.0]])
    a3, a4, a5 = np.linalg.solve(m, np.array([r0, r1, r2]))
    d = a0 + a1 * t + a2 * t**2 + a3 * t**3 + a4 * t**4 + a5 * t**5
    dd = a1 + 2 * a2 * t + 3 * a3 * t**2 + 4 * a4 * t**3 + 5 * a5 * t**4
    ddd = 2 * a2 + 6 * a3 * t + 12 * a4 * t**2 + 20 * a5 * t**3
    dddd = 6 * a3 + 24 * a4 * t + 60 * a5 * t**2
    return d, dd, ddd, dddd


class LatticePlanner:
    def __init__(self, cfg: LatticeConfig):
        self.cfg = cfg
        self.committed: Optional[Candidate] = None
        self.committed_s0: float = 0.0     # 確定時の絶対弧長（世界座標での保持）
        self.committed_at: float = 0.0
        self.last_d1: float = 0.0

    # ------------------------------------------------------------------
    def generate(self, d0: float, dd0: float, v: float,
                 base_kappa, ub, lb) -> List[Candidate]:
        """現在状態から候補を生やし、実行不能なものに理由を付けて落とす。

        base_kappa/ub/lb は候補の弧長サンプル点における参照線の曲率と左右の空き。
        """
        cfg = self.cfg
        out = []
        for L in cfg.maneuver_lengths:
            t = np.linspace(0.0, 1.0, cfg.n_samples)
            s = t * L
            for d1 in cfg.lateral_targets:
                d, dd_t, ddd_t, dddd_t = quintic(d0, dd0 * L, d1, t)
                # t での微分を弧長での微分へ（d/ds = (1/L) d/dt）
                d_s2 = ddd_t / (L * L)
                d_s3 = dddd_t / (L * L * L)
                # 横プロファイルが要求する追加曲率（小角近似: kappa ≈ d''(s)）
                kappa_extra = d_s2
                kappa_total = np.asarray(base_kappa) + kappa_extra
                # 操舵角と、そのレート。dδ/dt = (dδ/ds)·v
                delta = np.arctan(cfg.wheel_base * kappa_total)
                ddelta_ds = np.gradient(delta, s if s[-1] > 0 else None)
                max_rate = float(np.max(np.abs(ddelta_ds)) * max(v, 0.1))

                c = Candidate(d1=d1, length=L, s=s, d=d, kappa_extra=kappa_extra,
                              max_steer_rate=max_rate)

                # 【足切り1】操舵レート。実効上限は gain で割った値。
                if max_rate > cfg.steer_rate_max / cfg.steer_gain:
                    c.feasible = False
                    c.reason = f"操舵レート{max_rate:.2f}>{cfg.steer_rate_max/cfg.steer_gain:.2f}"
                    out.append(c)
                    continue
                # 【足切り2】走路からはみ出さないか。5次は d'(0)=0 なら単調なので
                # 端点だけ見れば足りるが、初速があると膨らむのでサンプル全点を見る。
                # （Bezier の凸包性で欲しかった保証はこの3行で足りる。しかもこちらは厳密）
                over = np.maximum(0.0, d - (np.asarray(ub) - cfg.wall_clearance)) + \
                    np.maximum(0.0, (np.asarray(lb) + cfg.wall_clearance) - d)
                if float(np.max(over)) > 0.0:
                    c.feasible = False
                    c.reason = f"走路外{float(np.max(over)):.2f}m"
                    out.append(c)
                    continue
                c.jerk = float(np.sum(d_s3 ** 2))
                out.append(c)
        return out

    # ------------------------------------------------------------------
    def evaluate(self, cands: List[Candidate], rivals_sd, ub, lb) -> List[Candidate]:
        """候補を採点する。**他車は全台**見る（1台しか見ないのが 2026-08-01 の敗因）。

        rivals_sd は [(s_rel, d, v_lon), ...]。候補と同じ弧長基準に落としてから渡す。
        """
        cfg = self.cfg
        for c in cands:
            if not c.feasible:
                continue
            cost = 0.0
            # 進捗: 長い候補ほど前へ進む
            cost -= cfg.w_progress * c.length
            # 参照線からの逸脱: 用が無ければラインへ戻る
            cost += cfg.w_offset * float(np.sum(c.d ** 2)) / len(c.d)
            # 横ジャーク
            cost += cfg.w_jerk * getattr(c, "jerk", 0.0)
            # 壁: 許容量を超える前から立ち上げる。「あと0.8mだが許容内」がノーコストだと、
            # 他車回避が狭い側へ寄るのを止められない（1位が実測で記録）。
            room_l = np.maximum(0.0, (np.asarray(ub) - cfg.wall_clearance) - c.d)
            room_r = np.maximum(0.0, c.d - (np.asarray(lb) + cfg.wall_clearance))
            near = (np.maximum(0.0, cfg.wall_influence - room_l) ** 2 +
                    np.maximum(0.0, cfg.wall_influence - room_r) ** 2)
            cost += cfg.w_wall * float(np.sum(near)) / len(c.d)
            # 他車: 経路フレームの楕円。等方円だと横に大きすぎ、実際には安全な並走を
            # 脅威と誤認して壁側へ寄る圧力になる。
            for s_rel, d_r, _ in rivals_sd:
                lon = c.s - s_rel
                lat = c.d - d_r
                dist = np.sqrt((lon / cfg.r_safe_lon) ** 2 + (lat / cfg.r_safe_lat) ** 2)
                cost += cfg.w_obstacle * float(np.sum(np.maximum(0.0, 1.0 - dist) ** 2)) / len(c.d)
            # 乗り換え: **既に確定した候補がある場合だけ**、そこから離れることに
            # コストを払わせる（点滅防止）。確定が無い初回にも効かせると
            # last_d1 の初期値 0 が「線上に留まる」方向のバイアスになり、
            # 前が塞がっていても d1=0 を選ぶ（オフライン検証で実際に踏んだ）。
            if self.committed is not None:
                cost += cfg.w_switch * abs(c.d1 - self.committed.d1)
            c.cost = cost
        return cands

    # ------------------------------------------------------------------
    def select(self, cands: List[Candidate], now: float) -> Optional[Candidate]:
        """最小コストの候補を選ぶ。ヒステリシス中は確定済みを保持する。"""
        feasible = [c for c in cands if c.feasible]
        if not feasible:
            return self.committed          # 全滅なら今のまま（勝手に線へ戻らない）
        if (self.committed is not None
                and now - self.committed_at < self.cfg.replan_hold_sec):
            return self.committed
        best = min(feasible, key=lambda c: c.cost)
        if self.committed is None or best.d1 != self.committed.d1 \
                or best.length != self.committed.length:
            self.committed_at = now
        self.committed = best
        self.last_d1 = best.d1
        return best

    @staticmethod
    def skip_summary(cands: List[Candidate]) -> str:
        """なぜ候補が残らなかったのかを1行で。切り分けができないと調整もできない
        （2026-07-31 に推測で10方式を入れて全て撤回した）。"""
        if not cands:
            return "候補なし"
        n_ok = sum(1 for c in cands if c.feasible)
        reasons = {}
        for c in cands:
            if not c.feasible:
                key = c.reason.split("{")[0][:6]
                reasons[key] = reasons.get(key, 0) + 1
        detail = " ".join(f"{k}×{v}" for k, v in sorted(
            reasons.items(), key=lambda kv: -kv[1])[:3])
        return f"可 {n_ok}/{len(cands)}  {detail}"
