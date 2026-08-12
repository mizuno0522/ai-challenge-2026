#!/usr/bin/env python3
"""復帰動作をシミュレータ抜きで評価する（isolated test）。

なぜ要るのか
------------
ハイブリッド破綻の主因は復帰が終わらないことだった。実測で **1回の復帰に30〜65秒**
かかり、`max_phases=8` を使い切っている（600秒で 0.91〜2.70周、停止 48〜67%）。

実機の A/B は分散が大きく、しかも 2026-08-02 の検証で**相手を決定論的にしても
縮まない**ことが分かった（分散源は自車側）。ここも `mppi_isolated.py` と同じ手法で
シミュレータを外す。

壁に刺さった状態を人工的に作り、「何秒で・何回の切り返しで抜けるか」を測る。
車は運動学自転車、壁は直線で表現する。AWSIM の物理そのものではないので**絶対値は
当てにならない**が、設定を振ったときの優劣は数秒で分かる。

使い方:
    python3 recovery_isolated.py
    python3 recovery_isolated.py --sweep max_phases 2 3 4 8
"""

import argparse
import math
from dataclasses import dataclass

import numpy as np

# AWSIM の実測値（[[reverse_time_floor_20260730]]）。後退はここで頭打ちになるので、
# 速度を上げても時間は縮まらない。距離だけが効く。
AWSIM_REVERSE_SPEED_CAP = 1.39
WHEEL_BASE = 1.087


@dataclass
class RecoveryConfig:
    reverse_speed: float = 1.5
    reverse_max_distance: float = 5.0
    reverse_max_duration: float = 5.0
    forward_speed: float = 2.0
    forward_max_duration: float = 2.5
    forward_progress: float = 0.5
    # 【ノード側の既定に同期・2026-08-06】この既定はノード(stuck_recovery.py)が
    # 2026-08-02 の e40b0f3 で直された値に **追随していなかった**。
    #   escape_speed 2.0（＝forward_speed と同値で原理的に成立しない）
    #   max_phases 8 / total_timeout 0（無効）
    # のまま残っていたため、試験は「修正前の設定」を測り続けて 0/5 を出していた。
    # ノードは既に escape_speed=1.2 / max_phases=3 / total_timeout=12.0 に直っている。
    max_phases: int = 3
    escape_speed: float = 1.2
    steer_max: float = 0.45
    heading_gain: float = 1.0
    max_reverse_yaw: float = 0.7
    total_timeout: float = 12.0       # 0 で無効。全体の打ち切り[s]


def simulate(cfg: RecoveryConfig, wall_x: float, x0: float, y0: float,
             yaw0: float, path_yaw: float = 0.0, dt: float = 1 / 30,
             t_max: float = 90.0):
    """壁に刺さった状態から復帰を回す。

    壁は x = wall_x の垂直線（x > wall_x が壁の中）。車は壁を越えられない。
    path_yaw は本来進むべき向き。戻り値は (脱出できたか, 所要時間, 切り返し回数)。
    """
    x, y, yaw = x0, y0, yaw0
    v = 0.0
    phase_reverse = True
    phase_t = 0.0
    phase_x, phase_y, phase_yaw = x, y, yaw
    phases = 0
    t = 0.0
    while t < t_max:
        if cfg.total_timeout > 0.0 and t >= cfg.total_timeout:
            return False, t, phases            # 打ち切り
        moved = math.hypot(x - phase_x, y - phase_y)

        # 相の切り替え
        if phase_reverse:
            if phase_t >= cfg.reverse_max_duration or moved >= cfg.reverse_max_distance:
                phase_reverse = False
                phase_t = 0.0; phase_x, phase_y, phase_yaw = x, y, yaw
        else:
            if abs(v) >= cfg.escape_speed:
                return True, t, phases         # 脱出できた
            if phase_t >= cfg.forward_max_duration:
                if moved < cfg.forward_progress:
                    phase_reverse = True
                    phases += 1
                phase_t = 0.0; phase_x, phase_y, phase_yaw = x, y, yaw
        if phases >= cfg.max_phases:
            return False, t, phases            # 切り返し上限

        # 操舵。後退は効きが逆なので反転。
        # 【符号をノードに同期・2026-08-10】head_err は「参照線よりどれだけ左を向いているか」
        # なので、向きを戻す舵は **負** 。以前は +head_err で、5シナリオすべてで
        # 開始時より方位誤差を増やしたまま「脱出できた」と出していた
        # （+10°→+52°, +103°→+138°）。成功判定が速度だけなのでこの試験は気付けなかった。
        head_err = (yaw - path_yaw + math.pi) % (2 * math.pi) - math.pi
        fwd = -cfg.heading_gain * head_err
        steer = fwd if not phase_reverse else -fwd
        steer = max(-cfg.steer_max, min(cfg.steer_max, steer))
        # 1相で回りすぎない（移植し忘れて逆走させた保護）
        turned = abs((yaw - phase_yaw + math.pi) % (2 * math.pi) - math.pi)
        if turned >= cfg.max_reverse_yaw:
            steer = 0.0

        # 前進/後退。AWSIM は後退速度を頭打ちにする。
        tgt = (min(cfg.reverse_speed, AWSIM_REVERSE_SPEED_CAP) if phase_reverse
               else cfg.forward_speed)
        v += (tgt - v) * min(1.0, 4.0 * dt)     # 一次遅れで目標へ
        sgn = -1.0 if phase_reverse else 1.0
        yaw += sgn * v * math.tan(steer) / WHEEL_BASE * dt
        nx = x + sgn * v * math.cos(yaw) * dt
        ny = y + sgn * v * math.sin(yaw) * dt
        # 壁：めり込めない。当たったら速度を殺す（実車が刺さる状況の再現）
        if nx > wall_x:
            nx = wall_x; v *= 0.2
        x, y = nx, ny
        t += dt; phase_t += dt
    return False, t, phases


def scenarios():
    """壁への刺さり方を何通りか。実測ログで見た状況を写す。"""
    return [
        # (名前, 壁位置, 初期x, 初期y, 初期yaw, 本来の向き)
        ("正面から浅く",   0.0, -0.05, 0.0, math.radians(10),  0.0),
        ("正面から深く",   0.0, -0.02, 0.0, math.radians(30),  0.0),
        ("斜めに刺さる",   0.0, -0.02, 0.0, math.radians(60),  0.0),
        ("ほぼ直角",       0.0, -0.02, 0.0, math.radians(85),  0.0),
        ("横向き(+1.79)",  0.0, -0.02, 0.0, 1.79,              0.0),
    ]


def bench(label, cfg):
    ok_n, ts, phs = 0, [], []
    for name, wx, x0, y0, yaw0, pyaw in scenarios():
        ok, t, p = simulate(cfg, wx, x0, y0, yaw0, pyaw)
        ok_n += ok; ts.append(t); phs.append(p)
    detail = "  ".join(f"{n.split('(')[0]}:{'○' if simulate(cfg,*a[1:])[0] else '×'}"
                       f"{simulate(cfg,*a[1:])[1]:.0f}s"
                       for n, a in zip([s[0] for s in scenarios()], scenarios()))
    print(f"{label:26s} 成功 {ok_n}/5  合計 {sum(ts):5.1f}s  最長 {max(ts):5.1f}s  "
          f"切返 {sum(phs)}")
    return dict(ok=ok_n, total=sum(ts), worst=max(ts))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", nargs="+", default=None)
    args = ap.parse_args()
    if args.sweep:
        name, vals = args.sweep[0], [float(v) for v in args.sweep[1:]]
        bench("現行", RecoveryConfig())
        for v in vals:
            kw = {name: int(v) if name in ("max_phases",) else v}
            bench(f"{name}={v}", RecoveryConfig(**kw))
    else:
        bench("現行(ノード既定と同期)", RecoveryConfig())
        bench("phases 3", RecoveryConfig(max_phases=3))
        bench("rev 3.0s", RecoveryConfig(reverse_max_duration=3.0))
        bench("phases3 + rev3.0s", RecoveryConfig(max_phases=3, reverse_max_duration=3.0))
        bench("+ 総時間12s", RecoveryConfig(max_phases=3, reverse_max_duration=3.0,
                                            total_timeout=12.0))


if __name__ == "__main__":
    main()
