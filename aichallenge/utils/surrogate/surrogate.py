#!/usr/bin/env python3
"""高速サロゲート: AWSIM 抜きで **本物の RaceTactics + MPPI** を回す（決勝ブランチの土台）。

    python3 surrogate.py race  <run.npz> [--t-max 330] [--tset k=v ...] [--mset k=v ...] [--seed 0] [--json out]
    python3 surrogate.py replay <run.npz> [--tset k=v ...]      # 記録した自車軌跡を流し戦術層の判断だけ再生（検算用）

設計（[[replay_harness_fixes_only_the_rivals]] と同じ思想・ただし ROS も AWSIM も無い）:
  * 相手 = クラウド bag の /v2x を再生（extract_race.py の npz）。反応しない。
  * 自車 = scripts/mppi_overtake_iso.py と同じ plant（後輪基準の自転車モデル・ワイヤ 1.639×実現 0.515・τ0.25・加速上限 0.5）
  * 参照線/幅 = load_ref()（t48 + 占有格子のレイ）＝ノードと同じ作り
  * 接触 = 4隅の壁距離（corner_clearance）と相手との中心間距離（contact_sep 1.85）
      壁: 罰 1.39m/s×6.3秒。さらに v<0.3 が STUCK_SEC 続いたら「脱出」を固定コスト WALL_RESET_SEC で置き換えて線へ戻す
          （escape_executor は ROS 依存なので v1 では持たない。⚠️ 脱出の質はここでは測れない）
      相手: 罰 1.39m/s×10秒（AWSIM の追突罰と同じ長さ）
  * 時間軸 = bag の秒。自車は bag の「動き出し」で発進する（相手の再生と位相を合わせる）
⚠️ 絶対秒は較正していない。**同じ npz・同じ seed で設定だけ振ったときの優劣**を見る道具。
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parents[2] / "workspace/src/aichallenge_submit/multi_purpose_mpc_ros"
sys.path.insert(0, str(_PKG))
sys.path.insert(0, str(_PKG / "scripts"))
from mppi_overtake_iso import (load_ref, corner_clearance,            # noqa: E402
                               WIRE_GAIN, REALIZE_RATIO, STEER_TAU,
                               PENALTY_SPEED, PENALTY_SEC)
from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig            # noqa: E402
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig  # noqa: E402

CONTACT_SEP = 1.85          # [m]（旧）中心間の接触距離。現在は車体長方形の重なりで判定
CONTACT_MARGIN = 0.275      # [m] 車体長方形を片側これだけ膨らませる（実効 幅 1.85＝AWSIM の真横罰の実測 1.74-1.80 罰・1.86 無罰）
RIVAL_PENALTY_SEC = 10.0    # [s] 追突罰
WALL_CLEAR_CONTACT = 0.0    # [m] 4隅の壁距離がこれ以下（＝占有セルの中）…
WALL_MIN_SEC = 0.6          # …が、これだけ続いたら壁接触。bag 3本で較正: 実際の壁罰 1-2 件/本に対し 3/2/1 件（0.05m/瞬時だと 3-6 件）
STUCK_SEC = 3.0             # [s] v<0.3 がこれだけ続いたら詰み
WALL_RESET_SEC = 12.0       # [s] 詰みの固定コスト（脱出の代役。実測の脱出 1 回は 5-30 秒）
PLANT_A_MAX = 0.5           # [m/s^2] AWSIM 実測の加速（[[stopping_costs_15_seconds]]）
DT = 1.0 / 30.0
WARMUP_SEC = 3.0            # [s] 途中から始めるときの開ループ・ウォームアップ


# ノードが declare_parameter で上書きしている値（Explore の調査 2026-08-26）
NODE_TACTICS = dict(overlap_active_m=3.0, lane_pick_m=10.0, lane_room_aware=True,
                    stalled_lead_floor_skip=1.2, pass_gate_need=2.50, gate_latch_sec=3.0,
                    trigger_dist=14.0, lookahead=20.0, stalk_dist=18.0, pass_clearance=1.7,
                    max_offset=2.5, stalk_offset=0.8, kappa_max=0.20, kappa_hard_max=0.28)
NODE_MPPI = dict(v_cmd_max=12.5, rollout_a_max=0.50,
                 steer_realize_gain=REALIZE_RATIO * WIRE_GAIN, steer_tau=STEER_TAU)


BODY_FRONT, BODY_REAR, BODY_HALF_W = 1.554, -0.510, 0.650   # [m] MPPIConfig と同じ車体


def _rect_corners(x, y, psi):
    c, sn = math.cos(psi), math.sin(psi)
    return [(x + dx * c - dy * sn, y + dx * sn + dy * c)
            for dx, dy in ((BODY_FRONT, BODY_HALF_W), (BODY_FRONT, -BODY_HALF_W),
                           (BODY_REAR, -BODY_HALF_W), (BODY_REAR, BODY_HALF_W))]


def bodies_overlap(x1, y1, psi1, x2, y2, psi2, margin=0.0):
    """2 台の車体（向き付き長方形）が重なるか（分離軸定理・4 軸）。margin>0 で膨らませる。"""
    if math.hypot(x1 - x2, y1 - y2) > 2.4 + 2 * margin:
        return False
    A, B = _rect_corners(x1, y1, psi1), _rect_corners(x2, y2, psi2)
    for psi in (psi1, psi2):
        for ax, ay in ((math.cos(psi), math.sin(psi)), (-math.sin(psi), math.cos(psi))):
            pa = [ax * px + ay * py for px, py in A]
            pb = [ax * px + ay * py for px, py in B]
            if max(pa) + margin < min(pb) or max(pb) + margin < min(pa):
                return False
    return True


def rival_laps_at(d, ref, t_bag, j, total_s):
    """相手 j の bag 時刻 t_bag までの周回数（再生位置を参照線に投影して巻き戻し）。"""
    T = d["riv_t"]; xy = d["riv_xy"][:, j, :]
    m = np.isfinite(xy[:, 0]) & (T <= t_bag)
    if m.sum() < 2:
        return 0.0
    pts = xy[m][::5]
    wp = ref.grid.query(pts[:, 0], pts[:, 1])
    ss = ref.s[wp]
    ds = np.diff(ss); ds[ds < -total_s / 2] += total_s; ds[ds > total_s / 2] -= total_s
    return float(ds.sum() / total_s)


def _kv(pairs):
    out = {}
    for p in pairs or []:
        k, v = p.split("=", 1)
        try:
            out[k] = json.loads(v)
        except json.JSONDecodeError:
            out[k] = v
    return out


def _project(ref, x, y):
    wp = int(ref.grid.query(np.array([x]), np.array([y]))[0])
    dx, dy = x - ref.x[wp], y - ref.y[wp]
    lat = math.cos(ref.psi[wp]) * dy - math.sin(ref.psi[wp]) * dx
    return wp, float(ref.s[wp]), lat


class RivalReplay:
    """npz の相手を時刻 t[bag 秒] で返す。速度は 0.2 秒差分 + ノードと同じ 50/50 平滑。"""

    def __init__(self, d, reactive=True):
        self.t = d["riv_t"]
        self.xy = d["riv_xy"]          # (N, M, 2)
        self.M = self.xy.shape[1]
        self._v = np.zeros((self.M, 2))
        self.reactive = reactive
        self.lag = np.zeros(self.M)    # [s] 相手ごとの再生の遅れ（最小限の反応: 後ろから突っ込む相手は待つ）
        self.lag_sec = 0.0             # 診断: 遅らせた延べ秒

    def at(self, t, ego=None, dt=None):
        out = []
        for j in range(self.M):
            tj = t - self.lag[j]
            k = int(np.searchsorted(self.t, tj)); k = min(max(k, 1), len(self.t) - 1)
            k0 = int(np.searchsorted(self.t, tj - 0.2)); k0 = min(max(k0, 0), k - 1)
            dtt = max(self.t[k] - self.t[k0], 1e-3)
            x, y = self.xy[k, j]
            if not np.isfinite(x):
                continue
            x0, y0 = self.xy[k0, j]
            if np.isfinite(x0):
                v = np.array([(x - x0) / dtt, (y - y0) / dtt])
                self._v[j] = 0.5 * self._v[j] + 0.5 * v
            vx, vy = float(self._v[j, 0]), float(self._v[j, 1])
            # 【反応する相手 v2・2026-08-27】再生の相手は自車が bag と違う場所に居ても構わず走る。
            # 相手**自身の進行方向**で前方 0-8m・横 1.5m 以内に自車が居るとき、相手は車間を保つ
            # （再生時計を止める/遅らせる＝減速して付いてくる）。横に避ける動きは持たない。
            # 自車が相手の後ろから詰める場合は手を入れない（前車に詰めるのは自車の責任＝接触は自車の罰）。
            if self.reactive and ego is not None and dt is not None:
                sp = math.hypot(vx, vy)
                if sp > 0.3:
                    c, sn = vx / sp, vy / sp
                    dx, dy = ego[0] - x, ego[1] - y
                    along = c * dx + sn * dy          # 相手から見て自車が前なら +
                    latr = -sn * dx + c * dy
                    if abs(latr) < 1.5 and 0.0 < along < 8.0:
                        slow = 1.0 if along < 4.0 else (8.0 - along) / 4.0
                        self.lag[j] += dt * slow
                        self.lag_sec += dt * slow
                        vx, vy = vx * (1.0 - slow), vy * (1.0 - slow)
            out.append((float(x), float(y), vx, vy))
        return out


def _ego_start(d, start_t=None):
    """bag の「動き出し」: |v|>0.5 になった最初のサンプル。start_t を渡すとその時刻の bag 状態から始める
    （陽性対照: 失点の直前の状態から再生して同じ場所で失点するか）。"""
    v = d["ego_v"]
    if start_t is None:
        k = int(np.argmax(np.abs(v) > 0.5))
        return float(d["ego_t"][k]), float(d["ego_x"][k]), float(d["ego_y"][k]), float(d["ego_yaw"][k]), 0.0, 0.0
    T = d["ego_t"]
    yaw_u = np.unwrap(d["ego_yaw"])
    yaw = float(np.interp(start_t, T, yaw_u))
    # 初期タイヤ角: ノードと同じくヨーレートから atan(wz*L/v)（コーナー途中から始めるとき 0 だと即壁）
    k = int(np.searchsorted(T, start_t)); k = min(max(k, 3), len(T) - 4)
    wz = (yaw_u[k + 3] - yaw_u[k - 3]) / max(T[k + 3] - T[k - 3], 1e-3)
    v0 = float(np.interp(start_t, T, v))
    d0 = math.atan(wz * 1.087 / v0) if v0 > 1.0 else 0.0
    return (float(start_t), float(np.interp(start_t, T, d["ego_x"])), float(np.interp(start_t, T, d["ego_y"])),
            yaw, v0, d0)


def build(tset, mset, seed):
    ref = load_ref()
    tset = dict(tset)
    line = tset.pop("line", None)          # 走行線の変種（line_variant.load_knots の形式）
    if line:
        from line_variant import shifted_ref, load_knots
        ref = shifted_ref(ref, load_knots(line))
    tcfg = TacticsConfig(**{**NODE_TACTICS, **tset})
    mcfg = MPPIConfig(**{**NODE_MPPI, "seed": seed, **mset})
    return ref, tcfg, mcfg


def race(npz, t_max, tset, mset, seed, laps_goal=6, start_t=None):
    d = np.load(npz)
    ref, tcfg, mcfg = build(tset, mset, seed)
    mppi = MPPI(mcfg, ref)
    tac = RaceTactics(tcfg)
    rivals_src = RivalReplay(d)
    total_s = float(ref.s[-1] + (ref.s[1] - ref.s[0]))

    t0, x, y, yaw, v0, d0 = _ego_start(d, start_t)
    state = np.array([x, y, yaw, v0])
    d_real = d0
    if start_t is not None:
        # ウォームアップ: 開始前 WARMUP_SEC を bag の自車状態で開ループに solve し、u_nom（前 tick の解）を作る。
        # ノードは常に前 tick の解を持つ。冷間でヘアピンの途中から始めると直進して地図に壁の無い内側を横切る（run79 で実測）。
        T = d["ego_t"]; yaw_u = np.unwrap(d["ego_yaw"])
        for tw in np.arange(start_t - WARMUP_SEC, start_t, DT):
            sw = np.array([np.interp(tw, T, d["ego_x"]), np.interp(tw, T, d["ego_y"]),
                           np.interp(tw, T, yaw_u), np.interp(tw, T, d["ego_v"])])
            wpw, _, latw = _project(ref, sw[0], sw[1])
            headw = (sw[2] - ref.psi[wpw] + math.pi) % (2 * math.pi) - math.pi
            rw = rivals_src.at(tw)
            capw, offw, _ = tac.update(ref, sw, latw, headw, rw, DT, float(mppi.v_target_ref[wpw]))
            mppi.solve(sw, rw or None, lateral_offset=offw, speed_cap=capw, steer0=d_real, lane=tac.lane)
    t = t0
    s_prev = _project(ref, x, y)[1]
    s_unwrapped = 0.0
    laps = 0.0
    lap_times = []; lap_t0 = t0
    penalty_left = 0.0
    stuck_t = 0.0
    wall_t = 0.0
    events = []          # (t_rel, s, kind, detail)
    ledger = dict(wall=0, rival=0, stuck=0, pin_sec=0.0, reset_sec=0.0)
    last_state = tac.state
    v_hist = []
    lat_hist = []
    sep_hist = []        # 追い越し中（OVERTAKE・相手が |縦|<2.5m）の車体系の横分離（相手ごとの最小）
    finish_t = None

    while t - t0 < t_max:
        wp, s_now, lat = _project(ref, state[0], state[1])
        head = (state[2] - ref.psi[wp] + math.pi) % (2 * math.pi) - math.pi
        rivals = rivals_src.at(t, state, DT)
        v_corner = float(mppi.v_target_ref[wp])
        cap, offset, _ = tac.update(ref, state, lat, head, rivals, DT, v_corner)
        if tac.state != last_state:
            events.append((round(t - t0, 2), round(s_now, 1), "state", f"{last_state}->{tac.state} off={offset:+.2f}"))
            last_state = tac.state
        # ログ属性は「読んだら消す」（mppi_controller と同じ。消さないと直前の行が残り s の分布が歪む）
        if getattr(tac, "commit_log", ""):
            events.append((round(t - t0, 2), round(s_now, 1), "commit", tac.commit_log)); tac.commit_log = ""
        if getattr(tac, "gate_hold_log", ""):
            events.append((round(t - t0, 2), round(s_now, 1), "hold", tac.gate_hold_log)); tac.gate_hold_log = ""
        for attr in ("hold_ban_log", "gate_hold_ban_log", "ban_hold_log"):
            if getattr(tac, attr, ""):
                events.append((round(t - t0, 2), round(s_now, 1), "hold", getattr(tac, attr))); setattr(tac, attr, "")
        steer, accel, _ = mppi.solve(state, rivals or None, lateral_offset=offset,
                                     speed_cap=cap, steer0=d_real, lane=tac.lane)
        # ---- plant ----
        if penalty_left > 0.0:
            penalty_left -= DT
            ledger["pin_sec"] += DT
            v_cap = PENALTY_SPEED
        else:
            v_cap = float("inf")
        v = max(0.0, state[3] + min(accel, PLANT_A_MAX) * DT)
        v = min(v, v_cap)
        d_tgt = REALIZE_RATIO * (steer * WIRE_GAIN)
        d_real = d_real + (d_tgt - d_real) * min(1.0, DT / STEER_TAU)
        psi = state[2] + v * math.tan(d_real) / mcfg.length * DT
        state = np.array([state[0] + v * math.cos(psi) * DT,
                          state[1] + v * math.sin(psi) * DT, psi, v])
        v_hist.append(v)
        lat_hist.append((round(t - t0, 2), round(s_now, 1), round(lat, 2), tac.state, round(v, 2), round(state[0], 2), round(state[1], 2), round(state[2], 3)))
        if tac.state == RaceTactics.OVERTAKE and rivals:
            c_, sn_ = math.cos(state[2]), math.sin(state[2])
            for rx, ry, _, _ in rivals:
                dx_, dy_ = rx - state[0], ry - state[1]
                if abs(c_ * dx_ + sn_ * dy_) < 2.5:
                    sep_hist.append(abs(-sn_ * dx_ + c_ * dy_))
        # ---- contacts ----
        wall_t = wall_t + DT if corner_clearance(state[0], state[1], state[2]) <= WALL_CLEAR_CONTACT else 0.0
        if penalty_left <= 0.0:
            if wall_t >= WALL_MIN_SEC:
                ledger["wall"] += 1
                penalty_left = PENALTY_SEC
                wall_t = 0.0
                events.append((round(t - t0, 2), round(s_now, 1), "wall", f"lat={lat:+.2f} v={v:.1f} state={tac.state}"))
            else:
                for rx, ry, rvx, rvy in rivals:
                    dx, dy = rx - state[0], ry - state[1]
                    dist = math.hypot(dx, dy)
                    if dist > 3.0:
                        continue
                    rsp = math.hypot(rvx, rvy)
                    rpsi = math.atan2(rvy, rvx) if rsp > 0.5 else float(ref.psi[_project(ref, rx, ry)[0]])
                    if bodies_overlap(state[0], state[1], state[2], rx, ry, rpsi, margin=CONTACT_MARGIN):
                        # 再生の相手は反応しない。**自車が詰めた接触だけ**を数える
                        # （自車の相手方向速度 > 相手の自車方向速度）。相手が突っ込んだ分は記録だけ（罰なし）。
                        ux, uy = dx / max(dist, 1e-6), dy / max(dist, 1e-6)
                        ego_close = v * (math.cos(state[2]) * ux + math.sin(state[2]) * uy)
                        riv_close = -(rvx * ux + rvy * uy)
                        if ego_close >= riv_close:
                            ledger["rival"] += 1
                            penalty_left = RIVAL_PENALTY_SEC
                            events.append((round(t - t0, 2), round(s_now, 1), "rival", f"lat={lat:+.2f} v={v:.1f} state={tac.state} close={ego_close:+.1f}/{riv_close:+.1f} dist={dist:.2f}"))
                        else:
                            ledger["rival_hit_us"] = ledger.get("rival_hit_us", 0) + 1
                            events.append((round(t - t0, 2), round(s_now, 1), "rival_hit_us", f"lat={lat:+.2f} v={v:.1f} state={tac.state} close={ego_close:+.1f}/{riv_close:+.1f} dist={dist:.2f}"))
                            penalty_left = 1.0    # 二重計上を避ける小さな不感時間
                        break
        # ---- stuck -> fixed-cost reset onto the line ----
        stuck_t = stuck_t + DT if (v < 0.3 and t - t0 > 5.0) else 0.0
        if stuck_t >= STUCK_SEC:
            ledger["stuck"] += 1
            ledger["reset_sec"] += WALL_RESET_SEC
            events.append((round(t - t0, 2), round(s_now, 1), "stuck", f"reset +{WALL_RESET_SEC:.0f}s"))
            state = np.array([float(ref.x[wp]), float(ref.y[wp]), float(ref.psi[wp]), 0.0])
            d_real = 0.0
            stuck_t = 0.0
            penalty_left = 0.0
            t += WALL_RESET_SEC
        # ---- progress ----
        ds = s_now - s_prev
        if ds < -total_s / 2:
            ds += total_s
        elif ds > total_s / 2:
            ds -= total_s
        s_unwrapped += ds
        s_prev = s_now
        laps = s_unwrapped / total_s
        if laps >= len(lap_times) + 1:
            lap_times.append(round(t - lap_t0, 1)); lap_t0 = t
        t += DT
        if finish_t is None and laps >= laps_goal:
            finish_t = t - t0
            break

    v_hist = np.array(v_hist)
    # 決勝の主指標: 自車のゴール（または t_max）時点で各相手が何周か → 自車より前の相手の数 = 順位−1
    t_end = t if finish_t is None else t0 + finish_t
    riv_laps = [round(rival_laps_at(d, ref, t_end - rivals_src.lag[j], j, total_s), 3) for j in range(rivals_src.M)]
    ahead = int(sum(1 for L in riv_laps if L > laps))
    # 決勝の主指標: 2 位のライン（相手の上から 2 番目の周回）との差 [m]。+なら 2 位以内。
    srt = sorted(riv_laps, reverse=True)
    p2_line = srt[1] if len(srt) >= 2 else (srt[0] if srt else 0.0)
    gap_p2_m = (laps - p2_line) * total_s
    sep = np.array(sep_hist) if sep_hist else np.array([])
    return dict(rival_laps=riv_laps, position=ahead + 1, gap_p2_m=round(gap_p2_m, 1), lap_times=lap_times,
                sep_median=(round(float(np.median(sep)), 2) if len(sep) else None),
                sep_lt185=(round(float((sep < 1.85).mean()), 2) if len(sep) else None), sep_n=int(len(sep)),
        npz=str(npz), t_max=t_max, finish_t=finish_t, laps=round(laps, 3),
        progress_40s=None, v_mean=float(v_hist.mean()) if len(v_hist) else 0.0,
        v_lt4_sec=float((v_hist < 4.0).sum() * DT), v_lt1_sec=float((v_hist < 1.0).sum() * DT),
        ledger=dict(ledger, rival_lag_sec=round(rivals_src.lag_sec, 1)), commits=[e for e in events if e[2] == "commit"],
        events=events, tset=tset, mset=mset, seed=seed, start_t=start_t,
        lat_hist=lat_hist[::3])


def replay(npz, tset):
    """記録した自車軌跡を 30Hz で流し、戦術層の遷移だけ再生する（検算: 🎯 の s とログを突き合わせる）。"""
    d = np.load(npz)
    ref, tcfg, _ = build(tset, {}, 0)
    tac = RaceTactics(tcfg)
    rivals_src = RivalReplay(d)
    mppi_v = MPPI(MPPIConfig(**NODE_MPPI, num_samples=8, horizon=5), ref).v_target_ref
    T = d["ego_t"]
    grid_t = np.arange(T[0], T[-1], DT)
    xs = np.interp(grid_t, T, d["ego_x"]); ys = np.interp(grid_t, T, d["ego_y"])
    vs = np.interp(grid_t, T, d["ego_v"])
    yaw_u = np.unwrap(d["ego_yaw"]); yaws = np.interp(grid_t, T, yaw_u)
    last = tac.state
    out = []
    for t, x, y, yaw, v in zip(grid_t, xs, ys, yaws, vs):
        wp, s_now, lat = _project(ref, x, y)
        head = (yaw - ref.psi[wp] + math.pi) % (2 * math.pi) - math.pi
        rivals = rivals_src.at(t)
        tac.update(ref, np.array([x, y, yaw, v]), lat, head, rivals, DT, float(mppi_v[wp]))
        if tac.state != last:
            out.append((round(float(t), 1), round(s_now, 1), f"{last}->{tac.state}", ""))
            last = tac.state
        if getattr(tac, "commit_log", ""):
            out.append((round(float(t), 1), round(s_now, 1), "COMMIT", tac.commit_log)); tac.commit_log = ""
        if getattr(tac, "gate_hold_log", ""):
            out.append((round(float(t), 1), round(s_now, 1), "HOLD", tac.gate_hold_log)); tac.gate_hold_log = ""
        for attr in ("hold_ban_log", "gate_hold_ban_log", "ban_hold_log"):
            if getattr(tac, attr, ""):
                out.append((round(float(t), 1), round(s_now, 1), "HOLD", getattr(tac, attr))); setattr(tac, attr, "")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["race", "replay"])
    ap.add_argument("npz")
    ap.add_argument("--t-max", type=float, default=330.0)
    ap.add_argument("--tset", nargs="*")
    ap.add_argument("--mset", nargs="*")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--start-t", type=float, default=None, help="bag のこの時刻の自車状態から始める（陽性対照）")
    ap.add_argument("--json")
    a = ap.parse_args()
    if a.mode == "replay":
        for row in replay(a.npz, _kv(a.tset)):
            print(*row)
        return
    r = race(a.npz, a.t_max, _kv(a.tset), _kv(a.mset), a.seed, start_t=a.start_t)
    print(f"finish={r['finish_t']} laps={r['laps']} v_mean={r['v_mean']:.2f} v<4={r['v_lt4_sec']:.1f} "
          f"v<1={r['v_lt1_sec']:.1f} ledger={r['ledger']}")
    for e in r["events"]:
        print("  ", *e)
    if a.json:
        Path(a.json).write_text(json.dumps(r, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
