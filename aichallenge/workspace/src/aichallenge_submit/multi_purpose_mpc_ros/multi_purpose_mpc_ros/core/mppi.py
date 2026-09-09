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


def reference_perimeter(ref, seam_fix: bool = False) -> float:
    """閉じた参照線の周長 [m]。

    ⚠️ 従来（seam_fix=False）は `s[-1] + (s[1]-s[0])` ＝ **先頭の線分**を足していたが、
    閉じているのは **最終点→先頭点** の線分。実測（traj_mincurv_t48）で
        ds[0]=1.0249 / 閉じる線分=0.0854 → 周長が **+0.939 m 過大**
    になり、S/F 線をまたぐ相手の車間が一律 0.94 m 水増しされる
    （最接近の実測: 真の車間 1.04 m を 1.98 m と読む＝接触距離 1.85 m の内外が反転）。
    """
    if not seam_fix:
        return float(ref.s[-1] + (ref.s[1] - ref.s[0]))
    return float(ref.s[-1] + float(np.hypot(float(ref.x[0]) - float(ref.x[-1]),
                                            float(ref.y[0]) - float(ref.y[-1]))))


def _wrap_to_pi(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


@dataclass
class MPPIConfig:
    """MPPI の設定。

    ⚠️【既定は **mppi_controller が実際に組む値** に揃えてある・2026-09-10】
    以前は core の既定が a_max 1.5 / v_max 9.72 / steer_realize_gain 1.0 / steer_tau 0.0 /
    v_cmd_max 0.0 / rollout_a_max 0.0 で、**ノードの実効値と 6 箇所違っていた**。
    これは実害を出した: 他車予測の座標系の欠陥を回転不変性で試験したとき、
    core の既定（rollout_a_max 0＝a_max 1.5 を使う）で書いたら**自車が予測の中で速く加速して
    +x でも相手に追いつき、両方 pen≈1 で差が消えて試験が通ってしまった**。
    ノードの実効値に直したら落ちた。
    ＝ **core の既定で書いた試験は、本番と違う条件を測る。**
    揃えたときに既存 213 本は 1 本も落ちなかったので、安全に統一できた。
    """
    # --- 探索 ---
    num_samples: int = 256      # K
    horizon: int = 33           # N
    rollout_dt: float = 0.08    # [s] N*dt = 2.6s 先読み
    temperature: float = 55.0   # λ。大きいほど平均的で滑らか
    sigma_steer: float = 0.055  # [rad]
    sigma_vcmd: float = 1.5     # [m/s]
    steer_knots: int = 8        # 操舵列を少数ノットの線形補間で表現（高周波を探索から排除）
    smooth_window: int = 9      # 【T7・2026-08-29】5→9: 混成 各4 で舵の反転 −55%・単独失点 −60%・崩れる本が消えた（analysis §11.2）# Savitzky-Golay 相当の時間方向平滑（0/1/2 で無効）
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

    # --- 【近接時だけ探索を広げる・2026-08-11 段階Aの実測で追加】 ---
    # 既定の設定は **低速で回避候補を1本も生成できない**。停止した相手が3m先に居る
    # 状況で K=256 本のロールアウトを直接数えた実測（横1.45m確保して縦に追い越す本数）:
    #     自車0.5m/s  既定(dt0.08, sigma0.055) …   0/256   先読み 3.1m(a_max実測値時)
    #                 sigma0.40 単独           …   0/256
    #                 sigma0.40 + dt0.15       …  56/256
    #     自車6.0m/s  既定                     … 110/256   ← 速度が出ていれば既定で足りる
    # ＝ 閉塞時にだけ探索を広げればよく、常時広げてはいけない。清走での実測:
    #     既定                 cte p95 0.18  方位p95 0.128  平均 8.0m/s
    #     sigma0.40+dt0.15     cte p95 2.33  方位p95 2.399  平均 4.2m/s  ← 破綻寸前
    # 0 で無効（既定＝従来と1bitも変わらない）。
    close_sigma_steer: float = 0.0   # [rad] 近接時の操舵ノイズ
    close_rollout_dt: float = 0.0    # [s]   近接時のロールアウト刻み
    close_speed_mps: float = 1.5     # 自車がこれ以下、かつ
    close_gap_m: float = 6.0         # 前方この距離以内に他車が居るとき発動
    # 【★D4b: ロールアウトを弧長で刻む・2026-09-10】0.0 で無効（＝従来と 1bit 同じ）。
    # 【なぜ要るか】先読みは **33 ステップ × 0.08 秒 = 2.64 秒で時間固定**。弧長は速度に比例するので
    #   8 m/s で 21 m ／ **0.2 m/s では 0.53 m**（車体長 2.06 m より短い）。全ロールアウトが
    #   ほぼ同じ場所で終わるのでコスト差が消え、**加重平均の舵が 0 に潰れる**（D4 の低速縮退）。
    #   曲がれない→壁コストで減速→弧長がさらに縮む、という正のフィードバック。
    # 【どうするか】1 ステップが進む弧長を `arc_step_m` に保つように dt を伸ばす:
    #       dt = clip(arc_step_m / max(v, arc_v_floor), rollout_dt, arc_dt_max)
    #   速度が出ていれば dt = rollout_dt のまま（＝高速域は従来と完全に同一）。
    # ⚠️ **solve ごとのスカラー**にしてある。ステップごと・サンプルごとに変えると
    #    `_cost` の他車予測の時刻ベクトル `t=(arange(N)+1)*dt` が破れる。
    # ⚠️ D4c（近接時だけ刻みを差し替え）は 32 レースで判定不能→不採用。こちらは
    #    **閾値でなく速度の連続関数**で、相手が居なくても効く点が違う。
    arc_step_m: float = 0.0          # [m] 1 ステップで進みたい弧長。0 で無効
    arc_v_floor: float = 0.5         # [m/s] これ以下は同じ扱い（dt の発散を止める）
    arc_dt_max: float = 0.30         # [s] 刻みの上限（地平が長くなりすぎると世界が変わる）
    # 【予測用の加速上限・同日】ロールアウトは a_max=1.5 を使うが、AWSIM の実加速は
    # 全開でも 0.36-0.58m/s²（[[stopping_costs_15_seconds]]）。3倍楽観な加速を前提に
    # すると先読み距離が水増しされ、実際には到達できない回避案を評価してしまう。
    # ⚠️ a_max は **出力の加速指令のクリップにも使われている**ので下げてはいけない
    #    （下げると本当に加速しなくなる）。予測にだけ使う値をここで分ける。
    # 0 で無効（a_max をそのまま使う＝従来動作）。
    rollout_a_max: float = 0.50

    # --- 【アクチュエータの較正・2026-08-20 実ログ3本で同定】 ---
    # ロールアウトは「選んだδが即座に実現する」前提だった。実測はそうではない:
    #     実現タイヤ角 = 0.515 * ワイヤ指令(t - 0.25s)     R²=0.99（3レースで 0.510-0.522）
    #     速度帯 1-3 / 3-5 / 5-6.5 / 6.5-12 m/s すべてで同じ比＝滑りではなく静ゲイン
    # ワイヤへは steering_tire_angle_gain_var(1.639) を掛けて出すので、内部δに対して
    # 実際に実現するのは 0.515*1.639 = **0.845倍**。これを予測に入れないと開ループの
    # 予測誤差が 1秒先で 1.57m（較正すると 0.12m、2秒先でも 0.28m）になり、
    # 壁までの余裕（0.2-0.7m）を評価できない＝ロールアウトが壁を見られない。
    # ⚠️ 出力のクリップには使わない（rollout_a_max と同じ扱い）。予測にだけ効く。
    # 既定は 1.0 / 0.0 ＝ 従来と1bitも変わらない。
    steer_realize_gain: float = 0.515 * 1.639   # 実現タイヤ角 / 内部δ
    steer_tau: float = 0.25            # [s] 一次遅れの時定数。0 で無効
    # 【実現タイヤ角の変化率上限・2026-08-22】0 で無効＝従来と1bit同じ。
    # ⚠️ ゲイン(0.844)と遅れ(τ=0.25)はロールアウトに入れたのに、**レートだけ入れて
    #    いなかった**。実測（3台6戦・v>3 の 35,127tick）:
    #        舵指令の変化率  MPC  中央0.38 p90 0.84 p99 1.45 rad/s
    #                        MPPI 中央0.88 p90 **2.33** p99 **4.02** rad/s
    #    AWSIM の maxSteerRate は **1.40 rad/s**（vehicle.yaml 実測）。
    #    ＝ MPPI は **10%以上の tick で物理的に追えない舵**を計画している。
    # なぜローパスでなくこれか: 出力段のローパスは τ と**直列に位相遅れを足す**ので
    # 追従（実現率0.983・横p90 0.52m）を悪化させうる。レート制限は**計画を実行可能な
    # 範囲に閉じ込める**だけなので、最適化器が自然に滑らかな解を選ぶ。
    steer_rate_max: float = 0.0       # [rad/s] 0 で無効

    # --- 車両 ---
    length: float = 1.087
    delta_max: float = np.deg2rad(32.0)
    a_min: float = -3.0
    a_max: float = 2.0
    throttle_kp: float = 5.0

    # --- 速度目標 ---
    v_max: float = 10.0
    # 【サンプリングの上限を目標から分離する・2026-08-22 実測で追加】
    # `v_max` は長らく **2つの役目**を兼ねていた:
    #   (a) 目標速度の上限（v_target_ref のクリップ）
    #   (b) 速度サンプルの上限（_sample の clip）
    # 目標が (a) で v_max に張り付く区間（この走行線では **71%**）では、
    # (b) のせいで **サンプルが下にしか振れない**。重み付き平均は必ず目標を下回り、
    # 達成速度は目標の **85%** に留まっていた（harness・1周）。
    #     サンプル上限 9.72(現行) -> 達成中央 8.27 (目標比0.85)  cte p95 0.62m
    #                  11.0      -> 8.77 (0.90)                 0.63m
    #                  12.5      -> 9.08 (0.93)                 0.62m
    #                  15.0      -> 9.13 (0.94)                 0.58m
    #   ＝ 速度は上がるのに追従は悪化しない。**目標は据え置きのまま**上限だけ分離する。
    # ⚠️ [[vehicle_width_is_not_read]] や safety_margin 0.906 と同じ「1つの数字に2つの役目」。
    # 0 で従来どおり（v_max を使う）。
    # 【★M1 SDF 壁コスト・2026-08-29】占有格子から距離場を作り、ロールアウトの各点で
    # 車体を **3 ディスク（r=0.56）** に近似して壁までの距離を引き、余裕を割った分だけ
    # 2 乗で罰する。0.0 で無効（挙動不変）。
    # 【なぜ要るか】既存の走路境界コストは**参照線に直交する ub/lb** で見ているので、
    # 車体のヨーも、参照線から外れた先の壁の形も見ていない。上位チームは SDF を
    # 持っており、0'（縦の上限）で速度だけ写したら失点で返したのはこれが無いため。
    w_sdf: float = 400.0        # 【T8 候補・2026-08-29】混成 ABBA 各 4 でピン帯秒 −86%・総秒不増（§11.5）
    sdf_margin: float = 1.3       # [m] これを割った分を罰する。0.9 は線の p10（2.0）より内側で発火 0-2.6%＝不活性、1.3 で成形する（§11.4-11.5）
    sdf_disc_r: float = 0.56      # [m] 3 ディスク近似の半径
    # 【★M2 カプセル相手コスト・2026-08-29】既定 False＝従来の楕円と完全に同一。
    # 楕円（自車を点・相手を 2.6×1.8 の楕円）は相手の向きも自車の車体も見ない。
    # 1 位チーム（CUDA MPPI）は相手をカプセル（2.36×1.12）、自車を 3 ディスクで見て、
    # 横予測 0.35 m を余裕に足し、後方の相手は無視する（§10 M2）。ここはその写し。
    # コストは楕円と同じ尺度 w_obs·max(0, 1 − dist/safe)² で、safe＝相手半幅＋ディスク半径
    # ＋横予測余裕＋obs_clearance（中心間 1.8 相当は 0.56+0.56+0.35+0.33）。
    obs_capsule: bool = True           # 【T12（T11 同梱）・2026-08-30】
    obs_cap_len: float = 2.36     # [m] 相手カプセルの全長
    obs_cap_wid: float = 1.12     # [m] 同 幅
    obs_lat_margin: float = 0.35  # [m] 横予測の不確かさを余裕に足す（1.0 は 09-01 に取り下げ）
    obs_clearance: float = 0.35   # [m] 車体の縁どうしで空けたい距離（ここからコストが立つ）
    obs_ignore_behind_m: float = 3.0   # [m] 自車の t=0 で進行方向にこれより後ろの相手は無視（0 で無効）
    # 【★止まれはハードに・2026-08-30 安全ゲート 1】ACC の cap は w_speed のソフト項でしか効かず、
    # 停止車の後ろで cap=0 でも 0.5-1.2 m/s で這って詰める（gate1 で接触・run70 の最接近 0-1.9 m も同型）。
    # cap がこの値未満（＝「止まれ」）のときだけ、速度入力チャネルを cap でハードに切る。
    # 通常の追従（cap ≥ この値）は従来どおり＝レースの挙動は変えない。0.0 で無効。
    hard_stop_cap_mps: float = 0.0
    # 【★T12・2026-08-30】いまの速度が cap をこれ以上超えているときだけ速度入力を cap でハードに切る。
    # ソフト cap（w_speed）は接近中に 3 m/s 以上の超過を許し（run117: cap 2.2 で 5.65）、追突した。
    # 追従が cap の近くにあるときは何もしない＝通常の追従は従来どおり。0.0 で無効。
    hard_cap_excess_mps: float = 0.0   # 【T12b・2026-08-30】ghost で単独でも +96 秒の臆病化＝OFF（§19.2）
    v_cmd_max: float = 12.5
    # 横シフト時にコーナー速度上限を平行曲線の曲率で引き直す。0/False で無効。
    offset_curvature_comp: bool = False
    ay_max: float = 11.5        # コーナー目標 v = sqrt(ay_max / kappa)。⚠️15.0 は T4 で戻した
    v_min_corner: float = 2.5

    # --- コスト重み ---
    # ⚠️ 【ノードと必ず揃えること・2026-08-11】mppi_controller.py が declare_parameter で
    #    w_cte / w_obs を上書きするので、ここが違うと **単体試験は走らない設定を測る**。
    #    実際 w_cte=3.0(コア) と 150.0(ノード) で最適な w_obs が 10000 と 30000 に割れた。
    #    w_obs は「線を離れる代償」との比で決まるので、w_cte と対で調整すること。
    w_cte: float = 150.0
    w_head: float = 20.0
    w_speed: float = 6.0
    w_prog: float = 1.0
    w_bound: float = 400.0
    # 【800 -> 10000・2026-08-11 段階Bの実測で変更】
    # 800 では **止まった車をすり抜けるほうが安い**。相手が10m先・自車6m/s での
    # コスト内訳（各群の最小値、K=256のロールアウトを直接分類して測定）:
    #     すり抜け(横<0.5m)  総 4606 = 他車由来 1505 + それ以外 2446
    #     回避(横>=1.45m)    総 9710 = 他車由来    0 + それ以外 9659
    #   ＝ 線を離れる代償 7213 に対し、他車ペナルティは最大 1505 しかない。
    #      避けるほうが2倍高いので、避けないのが最適解になっていた。
    # 閉ループ（停止車を置いた通過試験）:
    #     w_obs=  800  通過せず（真横 0.05〜0.45m ＝ すり抜け）
    #     w_obs= 5000  詰まりからは通過(2.4s/1.46m)、接近時は不足(1.31m)
    #     w_obs=10000  両方通過 2.3〜2.4秒・横 1.50〜1.56m （w_cte=3 のとき）
    # ノード実設定(w_cte=150)で測り直した結果 -> **30000**:
    #     w_obs=  800  不通過（横 0.06〜0.30m）
    #     w_obs=10000  詰まりは通過(2.4s)、接近時 1.41m で不足
    #     w_obs=30000  両方通過 2.3〜2.4秒・横 1.62〜1.63m  ← 採用
    #     w_obs=60000  避けすぎ。詰まりの通過が 9.6秒・終端 2.7m/s に落ちる
    # 清走への影響は無し（他車が居なければこの項は 0）:
    #     障害物なし  cte p95 0.18 / ジッタ 0.0297 / 平均 8.0m/s ← 800 と完全に同一
    #     他車2台     cte p95 0.19 -> 0.63、平均 8.0 -> 7.9m/s（＝避けている）
    w_obs: float = 30000.0
    w_dsteer: float = 30.0
    w_steer: float = 40.0
    w_wall: float = 200.0
    w_terminal: float = 3.0

    # --- 幾何 ---
    # ⚠️ 旧コメントは「自車半幅 0.725 + 余白」だったが **0.725 は誤り**。
    # vehicle_info.param.yaml の実車幅は wheel_tread 1.12 + overhang 0.09x2 = **1.30m**、
    # 半幅は **0.650m**。同じ誤りが race_tactics.py の side_room_clearance にもある。
    # 【実測・2026-08-23 クラウド run30/31】接触した tick の「境界までの残り」は
    #   中央 **0.98m** / p90 1.30m。＝ **0.85 では接触点より手前で効き始めない**。
    # 車体幾何からも独立に裏づけ: 半幅 0.650 + ヨー張り出し p90 **0.349** = **0.999m**
    #   （経路法線方向・クラウド11走行 34,210tick の実測）＝ 接触点の 0.98m と一致。
    # ⚠️ バリアは**コストであって硬い制約ではない**ので、上げても接触0にはならない。
    # ⚠️ `side_room_clearance`（RaceTactics のオフセット用）とは**別物**。
    #    あちらは 2026-08-22 に反証済み（0.85 のまま隅p10 0.81-1.21 を達成しており、
    #    1.20 を持つ MPC の 0.29-0.50 より良い）。偶然どちらも 0.85 なので混同しやすい。
    track_bound_clearance: float = 0.85
    # 【4隅で境界を見る・2026-08-21】0 で無効（従来＝中心を点として扱う）。
    # 正の値を入れると、境界コストと壁バリアを **車体4隅** の位置で評価し、
    # ここに入れた値（隅から壁までに残したい余裕[m]）で判定する。
    # なぜ要るか: 現行は中心1点を見て `track_bound_clearance` という定数で
    # ヨー張り出しをまとめて見込んでいる。定数は「直線でも最悪のヨーを見込む」ので
    # 走路を一律に絞り、harness では抜きが 13/18 -> 6-9/18 に落ちた。
    # ロールアウトは PSI を持っているのだから、張り出しは**計算できる**。
    # 隅で測れば絞るのはヨーが実際に付く場所だけになる。
    body_corner_bound: float = 0.0
    body_front: float = 1.554     # base_link から前端 [m]（vehicle_info）
    body_rear: float = -0.510     # 同 後端
    body_half_width: float = 0.650
    bound_floor: float = 0.30             # 狭所でこれ以下には縮めない
    wall_influence: float = 1.5           # [m] 壁バリアが立ち上がる距離
    r_safe_lon: float = 2.6               # 他車の楕円安全域（進行方向）
    r_safe_lat: float = 1.8               # 同（横方向）⚠️1.45 は A/B 不採用（2026-08-25）
    # 【真横だけ緩める・2026-08-25】楕円は縦2.6×横1.8の**対称形**なので、
    # 「相手の真横に並ぶ」ことに最大の罰がかかる。数値で見ると:
    #     横1.2m・縦0（真横）  罰 3333/点        ← 抜き切ろうとすると高い
    #     縦2.6m 後方へ下がる   罰 **0**          ← 這って下がるのがタダ
    #   進行報酬は満速2.64秒で **18**（w_prog=1）／100 にしても 1848 で、罰より3桁小さい。
    #   ＝ `w_prog` は梃子にならない（[[iso_seeds1_cannot_judge_pass_count]] の w_prog=100 否決の説明）。
    # ⚠️ 一律に横を縮めるのは **2026-08-25 に A/B で不採用**（1.45 で crash が全部
    #    「後方斜め」型＝縦1.5m/横1.17m で d=0.99 とほぼ罰なしになった）。
    #    そこで**縦位置の関数**にして、真横のときだけ緩め、後方斜めは従来のまま守る:
    #       r_lat_eff(lon) = r_safe_lat - (r_safe_lat - r_safe_lat_beside)*exp(-(lon/beside_lon_m)^2)
    #       |lon|=0 → 1.45 ／ |lon|=1.5 → 1.72（ほぼ従来）／ |lon|>2.6 → 罰ゼロ（従来と同じ）
    # 0.0 で無効（＝ r_safe_lat と完全に同一の挙動）。
    r_safe_lat_beside: float = 0.0
    beside_lon_m: float = 1.0             # 真横とみなす縦距離のスケール[m]
    obs_pred_lat_tau: float = 0.5         # [s] 他車横速度を予測に残す時定数
    # 【★A: 他車予測を車体（参照線）座標で行う・2026-09-09】False で従来と 1bit 同じ。
    # 従来は world-x を地平いっぱい外挿し world-y だけ tau で頭打ちにしていたが、
    # ovx/ovy は **map 座標**の位置差分なので「縦/横」ではない。コースが world-x を
    # 横切る区間では相手の前進がほぼ潰れ、**等速の前走車が止まった壁に見える**。
    # 実測（duel4 の 8 bag・94,176 tick）: 相手の前進 Δs の予測誤差 中央 −9.00 m
    # （|cosψ|<0.2 帯で −15.11 m）／「止まって見える」tick 33.8%。
    obs_pred_body: bool = True   # 【★09-09 既定 ON】duel4 32 レースで事前登録の合格線 5 項目すべて通過
    # 【★B: 周長を閉じる線分で出す・2026-09-09】False で従来（+0.939 m 過大）。
    seam_fix: bool = True        # 【★09-09 既定 ON】同上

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
        self._total_s = reference_perimeter(ref, cfg.seam_fix)
        self._close_active = False   # 直近の solve で近接広探索が効いたか（診断用）
        # ★M1: 距離場（宿主が set_sdf で入れる）。None なら壁コストは効かない。
        self._sdf = None             # [H, W] 各セルの最寄り占有までの距離[m]
        self._sdf_res = None
        self._sdf_ox = self._sdf_oy = None
        self._sdf_h = self._sdf_w = 0
        self.last_diag = {}          # 直近の solve の内部量（壁項が効く条件に入っているか）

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
    def set_sdf_margin(self, margin: float) -> None:
        """壁 SDF の margin をその場で差し替える（★2026-09-09）。

        ⚠️ 宿主が `dataclasses.replace` で cfg ごと差し替えると **cfg の共有が切れる**。
        MPPI は `self.cfg = cfg` と参照で持っており、走行中の重み差し替え（w_cte 等）と
        K 自動調整は宿主側の同じオブジェクトを書き換えることで効かせている。
        差し替えるとそれらが以後一切届かなくなるので、属性代入で済ませる。
        """
        self.cfg.sdf_margin = float(margin)

    # ------------------------------------------------------------------
    def set_sdf(self, occ_data, resolution, origin_x, origin_y):
        """占有格子から距離場を1回だけ作る（★M1・2026-08-29）。

        `occ_data` は `Map.data`（1=free / 0=occupied）。`distance_transform_edt` は
        **0 でない画素からの距離**を返すので、free を 1 として渡せば
        「各セルから最寄りの占有までの距離[px]」になる。解像度を掛けて [m] にする。

        ⚠️ 起動時に1回だけ。毎tick作ると 247ms かかる（走路幅の実測で計測済み）。
        ⚠️ 行は上下反転（画像座標）。`_sdf_at` の索引と対で合わせること。
        """
        from scipy.ndimage import distance_transform_edt
        free = (np.asarray(occ_data) != 0)
        self._sdf = distance_transform_edt(free).astype(np.float32) * float(resolution)
        self._sdf_res = float(resolution)
        self._sdf_ox, self._sdf_oy = float(origin_x), float(origin_y)
        self._sdf_h, self._sdf_w = self._sdf.shape
        return dict(shape=self._sdf.shape, res=self._sdf_res,
                    d_max=float(self._sdf.max()), d_median=float(np.median(self._sdf)))

    def _sdf_at(self, x, y):
        """各点の壁までの距離[m]。格子外は 0（＝壁扱い）にして外へ出さない。"""
        c = ((x - self._sdf_ox) / self._sdf_res + 0.5).astype(np.int32)
        r = ((self._sdf_h - 1) - (y - self._sdf_oy) / self._sdf_res + 0.5).astype(np.int32)
        inside = (c >= 0) & (c < self._sdf_w) & (r >= 0) & (r < self._sdf_h)
        d = np.zeros(x.shape, dtype=np.float32)
        cc = np.clip(c, 0, self._sdf_w - 1)
        rr = np.clip(r, 0, self._sdf_h - 1)
        d[inside] = self._sdf[rr[inside], cc[inside]]
        return d

    def _capsule_obs_cost(self, X, Y, PSI, ox, oy, ovx, ovy, px, py):
        """★M2（2026-08-29）相手をカプセル・自車を 3 ディスクで見た相手コスト [K]。

        相手の向きは速度（>1 m/s）から、遅ければ相手位置の参照線の向きから取る。
        カプセル＝中心線分（全長−幅）＋半径 幅/2。各ディスク中心から線分までの距離 dist に対し
        safe = 幅/2 + ディスク半径 + 横予測余裕 + obs_clearance で
        pen = max(0, 1 − dist/safe)² を 3 ディスクの最大で取り、w_obs を掛ける（楕円と同じ尺度）。
        `obs_ignore_behind_m` > 0 なら、t=0 の自車進行方向でそれより後ろの相手は 0。
        """
        cfg, ref = self.cfg, self.ref
        K, N = X.shape
        if cfg.obs_ignore_behind_m > 0.0:
            c0, s0 = np.cos(PSI[0, 0]), np.sin(PSI[0, 0])
            lon0 = c0 * (ox - X[0, 0]) + s0 * (oy - Y[0, 0])
            if lon0 < -cfg.obs_ignore_behind_m:
                return np.zeros(K)
        sp = float(np.hypot(ovx, ovy))
        if sp > 1.0:
            opsi = float(np.arctan2(ovy, ovx))
        else:
            opsi = float(ref.psi[int(ref.grid.query(np.array([ox]), np.array([oy]))[0])])
        half = max(0.0, 0.5 * (cfg.obs_cap_len - cfg.obs_cap_wid))
        ax, ay = np.cos(opsi) * half, np.sin(opsi) * half       # 線分の半ベクトル
        safe = 0.5 * cfg.obs_cap_wid + cfg.sdf_disc_r + cfg.obs_lat_margin + cfg.obs_clearance
        cs, sn = np.cos(PSI), np.sin(PSI)
        pen = np.zeros_like(X)
        seg2 = max(1e-9, 4.0 * (ax * ax + ay * ay))
        for dx in (cfg.body_rear + cfg.sdf_disc_r,
                   0.5 * (cfg.body_rear + cfg.body_front),
                   cfg.body_front - cfg.sdf_disc_r):
            cx = X + dx * cs; cy = Y + dx * sn
            # 線分 P0=(px−a, py−a) → P1=(px+a, py+a) への射影パラメータ u∈[0,1]
            p0x = px[None, :] - ax; p0y = py[None, :] - ay
            u = ((cx - p0x) * (2.0 * ax) + (cy - p0y) * (2.0 * ay)) / seg2
            u = np.clip(u, 0.0, 1.0)
            qx = p0x + u * 2.0 * ax; qy = p0y + u * 2.0 * ay
            dist = np.hypot(cx - qx, cy - qy)
            pen = np.maximum(pen, np.maximum(0.0, 1.0 - dist / safe) ** 2)
        self.last_diag["obs_cap_pen_max"] = float(pen.max())
        return cfg.w_obs * np.sum(pen, axis=1)

    def corner_wall_dist(self, X, Y, PSI):
        """★車体 **4 隅** の最小壁距離[m]（SDF）。SDF が無ければ None。

        ⚠️ `disc_wall_dist` は**中心線上の 3 ディスク**（`X + dx*cos`）で測っており、
        **横オフセットが無いので車体の隅に届かない**。楔は「隅が壁に当たる」形なので、
        楔の型の判定にディスク版を使うと**壁型を取りこぼす**。
        実測（2026-09-10・duel4 32 レース）: ディスク版が見る壁距離は中央 1.08 m で
        <0.5 m は 83 件中 11 件。同じ場面を 4 隅（占有格子）で測ると中央 **0.41 m**。
        型の比率が **壁 65% → 21%** に潰れていた。
        """
        if self._sdf is None:
            return None
        cfg = self.cfg
        X = np.asarray(X, dtype=float); Y = np.asarray(Y, dtype=float)
        PSI = np.asarray(PSI, dtype=float)
        cs, sn = np.cos(PSI), np.sin(PSI)
        out = None
        for dx, dy in ((cfg.body_front, cfg.body_half_width),
                       (cfg.body_front, -cfg.body_half_width),
                       (cfg.body_rear, cfg.body_half_width),
                       (cfg.body_rear, -cfg.body_half_width)):
            d = self._sdf_at(X + dx * cs - dy * sn, Y + dx * sn + dy * cs)
            out = d if out is None else np.minimum(out, d)
        return out

    def disc_wall_dist(self, X, Y, PSI):
        """★T9: 車体 3 ディスク（後・中・前）の最小壁距離[m]（SDF・ディスク半径ぶん引く）。
        SDF が無ければ None。戦術層の幅ゲートが壁の形を見るために使う（コストと同じ幾何）。"""
        if self._sdf is None:
            return None
        cfg = self.cfg
        X = np.asarray(X, dtype=float); Y = np.asarray(Y, dtype=float); PSI = np.asarray(PSI, dtype=float)
        cs, sn = np.cos(PSI), np.sin(PSI)
        out = None
        for dx in (cfg.body_rear + cfg.sdf_disc_r,
                   0.5 * (cfg.body_rear + cfg.body_front),
                   cfg.body_front - cfg.sdf_disc_r):
            d = self._sdf_at(X + dx * cs, Y + dx * sn) - cfg.sdf_disc_r
            out = d if out is None else np.minimum(out, d)
        return out

    def _lowpass(self, eps: np.ndarray) -> np.ndarray:
        """ノイズ列を時間方向に低域通過させる（LP-MPPI）。フィルタは起動時に1回作る。"""
        if self._sos is None:
            return eps
        from scipy.signal import sosfiltfilt
        # 零位相にするため双方向にかける（片方向だと遅れがそのまま探索の偏りになる）
        return sosfiltfilt(self._sos, eps, axis=-1)

    def _sample(self, sigma_steer: Optional[float] = None) -> np.ndarray:
        """[K, N, 2] の制御サンプルを作る。操舵はノット空間で引いてから展開する。

        sigma_steer を渡すと、その周期だけ探索幅を差し替える（近接時の広探索）。
        """
        cfg = self.cfg
        K, N = cfg.num_samples, cfg.horizon
        sig = cfg.sigma_steer if sigma_steer is None else sigma_steer
        if self._lift is not None:
            eps_knot = self._rng.normal(0.0, sig, size=(K, cfg.steer_knots))
            d_steer = eps_knot @ self._lift.T                      # [K, N]
        else:
            d_steer = self._rng.normal(0.0, sig, size=(K, N))
        d_v = self._rng.normal(0.0, cfg.sigma_vcmd, size=(K, N))
        # ロールアウト前にフィルタする。ここが LP-MPPI の要点で、
        # 平滑化を後段(smooth_window)に置くのとは別物。
        d_steer = self._lowpass(d_steer)
        d_v = self._lowpass(d_v)
        u = np.empty((K, N, 2))
        u[:, :, 0] = np.clip(self.u_nom[None, :, 0] + d_steer, -cfg.delta_max, cfg.delta_max)
        v_hi = cfg.v_cmd_max if cfg.v_cmd_max > 0.0 else cfg.v_max
        u[:, :, 1] = np.clip(self.u_nom[None, :, 1] + d_v, 0.0, v_hi)
        return u

    def _rollout(self, state: np.ndarray, u: np.ndarray,
                 rollout_dt: Optional[float] = None,
                 steer0: Optional[float] = None):
        """運動学自転車モデルで K 本を一括前進。戻り値は [K, N] の軌跡。

        rollout_dt を渡すとその周期だけ刻みを差し替える（近接時の先読み延長）。
        steer0 は現在**実現している**タイヤ角[rad]。steer_tau>0 のとき遅れの初期値に
        使う（渡さなければ 0 から立ち上がる分だけ悲観側になる）。
        """
        cfg = self.cfg
        K, N = u.shape[0], u.shape[1]
        x = np.full(K, state[0]); y = np.full(K, state[1])
        psi = np.full(K, state[2]); v = np.full(K, state[3])
        dt = cfg.rollout_dt if rollout_dt is None else rollout_dt
        # 予測にだけ使う加速上限（出力のクリップには a_max を使い続ける）
        a_hi = cfg.rollout_a_max if cfg.rollout_a_max > 0.0 else cfg.a_max
        # 実現タイヤ角の状態（一次遅れ）。tau=0 なら使わない。
        # ⚠️ steer0 は atan(wz*L/v) の逆算値で、**タイヤ角の物理上限を超えうる**。
        # atan の値域は ±pi/2 = 1.571rad に対し delta_max = 0.559rad(32度)。
        # 低速×高ヨーレート（コーナー低速・脱出のスピン）では
        #   v=1.5, wz=2.0 → atan(2.0*1.087/1.5) = 0.967rad = 55度 ＝ 上限の 1.7倍
        # になる。実タイヤはそこまで切れないので、これは滑り由来の**推定誤差**。
        # 掴まないと、全 K 本のロールアウトが最初の 3τ を「あり得ない舵」で始める＝
        # 予測軌道が現在のヨーレート方向へ強く曲がり、コスト地形ごと偏る。
        d0 = 0.0 if steer0 is None else float(np.clip(steer0, -cfg.delta_max, cfg.delta_max))
        d_real = np.full(K, d0)
        d_prev = np.full(K, d0)   # レート制限用（1ステップ前の実現タイヤ角）

        X = np.empty((K, N)); Y = np.empty((K, N))
        PSI = np.empty((K, N)); V = np.empty((K, N))
        for n in range(N):
            delta = u[:, n, 0] * cfg.steer_realize_gain
            if cfg.steer_tau > 0.0:
                d_real += (delta - d_real) * min(1.0, dt / cfg.steer_tau)
                delta = d_real
            if cfg.steer_rate_max > 0.0:
                # 実現タイヤ角は1ステップで rate_max*dt までしか動けない。
                # ⚠️ 遅れ(τ)の**後**に掛けること。τ は「追いつく速さ」、これは
                #    「1ステップで動ける上限」で別の制約。順序を逆にすると
                #    τ が上限を素通りさせる。
                lim = cfg.steer_rate_max * dt
                delta = np.clip(delta, d_prev - lim, d_prev + lim)
                d_real = delta
            d_prev = delta
            a = np.clip(cfg.throttle_kp * (u[:, n, 1] - v), cfg.a_min, a_hi)
            v = np.maximum(0.0, v + a * dt)
            psi = psi + v * np.tan(delta) / cfg.length * dt
            x = x + v * np.cos(psi) * dt
            y = y + v * np.sin(psi) * dt
            X[:, n] = x; Y[:, n] = y; PSI[:, n] = psi; V[:, n] = v
        return X, Y, PSI, V

    def _cost(self, X, Y, PSI, V, u, obstacles,
              lateral_offset: float = 0.0, speed_cap: float = float("inf"),
              rollout_dt: Optional[float] = None, lane=None) -> np.ndarray:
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
        # 【横シフト時は曲率が変わる・2026-08-22】
        # `v_target_ref` は起動時に**参照線の曲率**から焼いた値で、横にずれても同じ。
        # しかし平行曲線の曲率は κ' = κ / (1 - d·κ) で、**内側へずれると曲率が上がる**。
        # 幾何計算（t48・ay_max=11.5）:
        #     s=120.5 κ=0.194  線上 7.71m/s → 内1.5m 6.49m/s（**-16%**）
        #     s= 74.7 κ=0.181  線上 7.97    → 内1.5m 6.80  （-15%）
        #     コーナー102点の中央: 内1.0mで -8% / 内1.5mで -12%
        # ＝ 追い越しで内側へ出た自車に、**線上の速度上限をそのまま許していた**。
        # 実戦の壁接触は 100%カーブ中・半分が追い越し中（[[corner_overtake_raises_wall_contacts]]）
        # なので、機構としてここに当たる。
        # ⚠️ 外側へずれる場合は曲率が緩むので上限は上がるが、**上げない**（片側のみ）。
        #    速度を上げる方向の変更は別の危険を持ち込むうえ、検証していない。
        # 0 で無効（従来と1bit同じ）。
        v_ref_wp = self.v_target_ref[wp].reshape(K, N)
        if cfg.offset_curvature_comp and abs(lateral_offset) > 1e-3:
            kap = ref.kappa[wp].reshape(K, N)
            # 曲率中心側へのシフト量。参照線の左が正、κ>0 は左旋回なので
            # 「内側へずれた」＝ sign(κ) と offset の符号が一致するとき。
            d_in = lateral_offset * np.sign(kap)
            denom = 1.0 - d_in * np.abs(kap)
            kap_eff = np.where(denom > 0.2, np.abs(kap) / np.maximum(denom, 0.2), np.abs(kap))
            v_shift = np.sqrt(cfg.ay_max / np.maximum(kap_eff, 1e-4))
            v_ref_wp = np.minimum(v_ref_wp, v_shift)   # 下げる方向にだけ効かせる
        v_tgt = np.minimum(v_ref_wp, speed_cap)
        cost += cfg.w_speed * np.sum((V - v_tgt) ** 2, axis=1)

        # 進捗報酬。終端の弧長を減算する。周回の折り返しをまたぐと巨大な負値になるので、
        # 現在地からの前進量として扱い、半周を超える差は折り返しとみなして補正する。
        ds = rs[:, -1] - rs[:, 0]
        ds = np.where(ds < -self._total_s / 2.0, ds + self._total_s, ds)
        cost -= cfg.w_prog * ds

        # 【★M1 SDF 壁コスト・2026-08-29】車体を 3 ディスク（後・中・前）に近似し、
        # 距離場から壁までの距離を引いて、余裕を割った分を 2 乗で罰する。
        # 既存の走路境界コスト（下）は**参照線に直交する ub/lb** しか見ないので、
        # ヨーも、参照線から外れた先の壁の形も入らない。SDF はそれを見る。
        # ⚠️ w_sdf=0（既定）なら一切計算しない＝挙動もコストも不変。
        if cfg.w_sdf > 0.0 and self._sdf is not None:
            cs, sn = np.cos(PSI), np.sin(PSI)
            sdf_pen = np.zeros_like(cte)
            for dx in (cfg.body_rear + cfg.sdf_disc_r,
                       0.5 * (cfg.body_rear + cfg.body_front),
                       cfg.body_front - cfg.sdf_disc_r):
                d = self._sdf_at(X + dx * cs, Y + dx * sn)
                # ディスク半径ぶん食い込むので引く。余裕を割った分だけ罰する。
                sdf_pen += np.maximum(0.0, cfg.sdf_margin - (d - cfg.sdf_disc_r)) ** 2
            cost += cfg.w_sdf * np.sum(sdf_pen, axis=1)
            self.last_diag["sdf_pen_max"] = float(sdf_pen.max())
            self.last_diag["sdf_pen_mean"] = float(sdf_pen.mean())

        # 走路境界。定数の半幅ではなく実測の左右非対称な空きを使う。
        # 参照線が壁に近い区間で ub - clearance が負になるので床止めする。
        ub_eff = np.maximum(rub - cfg.track_bound_clearance, cfg.bound_floor)
        lb_eff = np.minimum(rlb + cfg.track_bound_clearance, -cfg.bound_floor)
        if cfg.body_corner_bound > 0.0:
            # 4隅それぞれを参照線へ投影し、その点の空きで判定する。
            # 隅は自分の位置に一番近い waypoint で測る（中心の wp を使うと、
            # ヨーが付いたときに 1.5m 先の隅を手前の幅で測ることになる）。
            cs, sn = np.cos(PSI), np.sin(PSI)
            over = np.zeros_like(cte)
            room_c = np.full_like(cte, 1e3)
            for dx, dy in ((cfg.body_front, cfg.body_half_width),
                           (cfg.body_front, -cfg.body_half_width),
                           (cfg.body_rear, cfg.body_half_width),
                           (cfg.body_rear, -cfg.body_half_width)):
                cx = X + dx * cs - dy * sn
                cy = Y + dx * sn + dy * cs
                wpc = ref.grid.query(cx.ravel(), cy.ravel())
                rxc = ref.x[wpc].reshape(K, N); ryc = ref.y[wpc].reshape(K, N)
                rpc = ref.psi[wpc].reshape(K, N)
                ctec = (np.cos(rpc) * (cy - ryc) - np.sin(rpc) * (cx - rxc))
                ubc = np.maximum(ref.ub[wpc].reshape(K, N) - cfg.body_corner_bound,
                                 cfg.bound_floor)
                lbc = np.minimum(ref.lb[wpc].reshape(K, N) + cfg.body_corner_bound,
                                 -cfg.bound_floor)
                over += np.maximum(0.0, ctec - ubc) + np.maximum(0.0, lbc - ctec)
                room_c = np.minimum(room_c, np.minimum(ubc - ctec, ctec - lbc))
        else:
            over = np.maximum(0.0, cte - ub_eff) + np.maximum(0.0, lb_eff - cte)
            room_c = None
        cost += cfg.w_bound * np.sum(over ** 2, axis=1)

        # 【相手を「罰の楕円」でなく「走路境界」にする・2026-08-25】
        # 膠着の正体: OVERTAKE で横目標は「相手の脇へ」なのに、他車楕円（縦2.6×横1.8）が
        # 「脇を通る経路」も罰するので、**並んだまま這う**が最小コストになる
        # （クラウド run61 t=165-250: OVERTAKE cap=∞ off=+1.0〜+2.5 を指令中に実車速 0-1.5 で 50秒）。
        # 楕円の形を変える2案（一律 1.45 / 縦位置の関数）は両方外れた
        # （[[lat145_rejected_closer_means_longer_alongside]] [[beside_ellipse_did_not_move_progress]]）。
        # ここは罰を弱めるのではなく**通路を作る**: 戦術層が「この相手は側 side で通れる
        # （相手の所の残り幅 slack>=0）」と判断した区間だけ、参照線座標の半平面
        #     左を抜く: cte >= lat_r + clear   ／   右を抜く: cte <= lat_r - clear
        # を w_bound の二次罰で課す。走路境界 ub/lb は触らない（bound_floor の丸めで
        # 参照線をまたぐ境界が表現できないため。半平面なら制約無し）。
        # 楕円は、横に出切る（|cte - lat_r| >= clear）まで残す＝真後ろからの追突は従来どおり守る。
        # lane が None なら**一字一句従来どおり**。
        if lane is not None:
            lm = lane["mask"][wp].reshape(K, N)
            if lane["side"] > 0.0:
                viol = np.maximum(0.0, lane["bound"] - cte)
            else:
                viol = np.maximum(0.0, cte - lane["bound"])
            cost += cfg.w_bound * np.sum((viol * lm) ** 2, axis=1)

        # 壁近接バリア。許容量を超える前から立ち上がるので、他車回避が狭い側へ
        # 寄るのを止められる。走路が広い区間では厳密に 0＝単独走行に無影響。
        if cfg.w_wall > 0.0:
            if room_c is not None:
                near = np.maximum(0.0, cfg.wall_influence - np.maximum(0.0, room_c)) ** 2
            else:
                room_l = np.maximum(0.0, ub_eff - cte)
                room_r = np.maximum(0.0, cte - lb_eff)
                near = (np.maximum(0.0, cfg.wall_influence - room_l) ** 2 +
                        np.maximum(0.0, cfg.wall_influence - room_r) ** 2)
            cost += cfg.w_wall * np.sum(near, axis=1)

        # 他車。経路フレームの楕円で見る。等方円だと横に大きすぎ、実際には安全な
        # 並走を脅威と誤認して壁側へ逃げる圧力になる。
        if obstacles is not None and len(obstacles):
            # ⚠️ ロールアウト刻みを差し替えたときは他車の予測もその刻みに合わせる。
            #    静止した相手では影響しないが、動く相手でずれると幻の位置を避ける。
            t = (np.arange(N) + 1) * (rollout_dt or cfg.rollout_dt)
            skip = lane["skip_obstacle"] if lane is not None else None
            for oi, (ox, oy, ovx, ovy) in enumerate(obstacles):
                if skip is not None and oi == skip:
                    continue   # 横に出切った相手。半平面が守るので楕円は外す（膠着の本体）
                # 横速度は時定数で頭打ちにする（旋回中の他車が走路を斜めに横断する幻を防ぐ）
                lat_scale = cfg.obs_pred_lat_tau * (1.0 - np.exp(-t / cfg.obs_pred_lat_tau))
                if cfg.obs_pred_body:
                    # ★A の修正: 相手の**居る所の参照方位**で縦横に分解してから外挿する。
                    # 縦は地平いっぱい、横だけ tau で頭打ち＝註釈が元々述べていた意図。
                    # 戦術層は同じ量を既にこう分解している（race_tactics `lat_rate`）。
                    wo = int(ref.grid.query(np.array([ox]), np.array([oy]))[0])
                    opsi_ref = float(ref.psi[wo])
                    # ⚠️ 参照線の向きは**継ぎ目で壊れている**（実測: 最終行の接線が 94° 誤り。
                    #    横 1-4 m のオフセットで |Δψ|>30° になる点が 1-5 個あり、最悪 179°）。
                    #    そこで分解すると相手の前進を**逆向きに**外挿しかねない＝修正が
                    #    新しい不具合になる。相手の進行方向と 90° 以上食い違うときは
                    #    参照線を信用せず、**相手の進行方向**を軸にする（横成分 0 ＝
                    #    素直な等速直線外挿で、従来の world 外挿より必ず良い）。
                    #    `_capsule_obs_cost` が相手の向きを決めるのと同じ流儀。
                    sp_o = float(np.hypot(ovx, ovy))
                    if sp_o > 1.0:
                        opsi_v = float(np.arctan2(ovy, ovx))
                        if abs(_wrap_to_pi(opsi_ref - opsi_v)) > 0.5 * np.pi:
                            opsi_ref = opsi_v
                    co, so = float(np.cos(opsi_ref)), float(np.sin(opsi_ref))
                    v_lon = co * ovx + so * ovy
                    v_lat = -so * ovx + co * ovy
                    d_lon, d_lat = v_lon * t, v_lat * lat_scale
                    px = ox + co * d_lon - so * d_lat
                    py = oy + so * d_lon + co * d_lat
                else:
                    px = ox + ovx * t
                    py = oy + ovy * lat_scale
                if cfg.obs_capsule:
                    # ★M2: 相手カプセル × 自車 3 ディスク。False なら下の楕円と完全に同一。
                    cost += self._capsule_obs_cost(X, Y, PSI, ox, oy, ovx, ovy, px, py)
                    continue
                ddx = X - px[None, :]; ddy = Y - py[None, :]
                # 他車位置の参照方位で縦横に分解する
                c, s_ = np.cos(rpsi), np.sin(rpsi)
                lon = c * ddx + s_ * ddy
                lat = -s_ * ddx + c * ddy
                # 真横だけ横半径を縮める（詳細は r_safe_lat_beside のコメント）。
                # 0.0 または r_safe_lat 以上なら従来と完全に同一。
                if 0.0 < cfg.r_safe_lat_beside < cfg.r_safe_lat:
                    r_lat_eff = cfg.r_safe_lat - (cfg.r_safe_lat - cfg.r_safe_lat_beside) * \
                        np.exp(-(lon / max(cfg.beside_lon_m, 1e-3)) ** 2)
                else:
                    r_lat_eff = cfg.r_safe_lat
                d = np.sqrt((lon / cfg.r_safe_lon) ** 2 + (lat / r_lat_eff) ** 2)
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
              speed_cap: float = float("inf"),
              steer0: Optional[float] = None, lane=None) -> Tuple[float, float, np.ndarray]:
        """1周期ぶん解く。

        :param state: [x, y, psi, v]
        :param obstacles: [(x, y, vx, vy), ...] 他車。None で単独走行。
        :param lateral_offset: 追従したい横位置[m]（参照線の左が正）。追い越しの横シフト。
        :param speed_cap: 車間追従(ACC)の速度上限[m/s]。inf で無制限＝ソロ挙動。
        :param steer0: 現在実現しているタイヤ角[rad]。steer_tau>0 のときだけ使う。
        :return: (steer[rad], accel[m/s^2], 予測軌跡[N,2])
        """
        cfg = self.cfg
        state = np.asarray(state, dtype=float)
        # 【近接時だけ探索を広げる】既定は close_* が 0 なので従来と同一。
        # 判定は「自車が遅い」かつ「進行方向の前方に他車が近い」。横に居るだけの車では
        # 発動しない（真横の追い越し中に探索を広げるとジッタで自分の追い越しを壊す）。
        sig, dt_c = None, None
        if (cfg.close_sigma_steer > 0.0 or cfg.close_rollout_dt > 0.0):
            if float(state[3]) <= cfg.close_speed_mps and obstacles:
                c, s_ = np.cos(state[2]), np.sin(state[2])
                for ox, oy, *_ in obstacles:
                    dx, dy = ox - state[0], oy - state[1]
                    lon = c * dx + s_ * dy
                    lat = -s_ * dx + c * dy
                    if 0.0 < lon <= cfg.close_gap_m and abs(lat) <= 3.0:
                        sig = cfg.close_sigma_steer or None
                        dt_c = cfg.close_rollout_dt or None
                        self._close_active = True
                        # ★陽性対照（§87）: 近接モードが実際に発火した tick と、そのうち
                        #   ロールアウト刻みを差し替えた tick を数える。速度別の内訳も持つ。
                        self.close_n = getattr(self, "close_n", 0) + 1
                        if dt_c:
                            self.close_dt_n = getattr(self, "close_dt_n", 0) + 1
                        if float(state[3]) <= 0.78:
                            self.close_deep_n = getattr(self, "close_deep_n", 0) + 1
                        break
                else:
                    self._close_active = False
            else:
                self._close_active = False
        # ★D4b: 弧長で刻む（既定 0.0 ＝無効）。近接の差し替え(dt_c)が優先。
        if dt_c is None and cfg.arc_step_m > 0.0:
            v0 = max(float(state[3]), cfg.arc_v_floor)
            dt_arc = cfg.arc_step_m / v0
            dt_c = float(min(max(dt_arc, cfg.rollout_dt), cfg.arc_dt_max))
            if dt_c > cfg.rollout_dt + 1e-9:
                self.arc_n = getattr(self, "arc_n", 0) + 1
                self.arc_dt_last = dt_c
            else:
                dt_c = None
        u = self._sample(sig)
        # ★止まれはハードに: cap が hard_stop_cap_mps 未満なら速度入力を cap で切る（0.0 で無効）
        hard_stop = cfg.hard_stop_cap_mps > 0.0 and speed_cap < cfg.hard_stop_cap_mps
        # ★T12: cap を大きく超えて接近しているときだけハードに切る（有限の cap のみ）
        if (cfg.hard_cap_excess_mps > 0.0 and np.isfinite(speed_cap)
                and float(state[3]) > speed_cap + cfg.hard_cap_excess_mps):
            hard_stop = True
        # ★T13: 戦術層が「近距離で速く接近中」と言っている周期だけ、cap をハードに切る
        if getattr(self, "hard_cap_force", False) and np.isfinite(speed_cap):
            hard_stop = True
        if hard_stop:
            u[:, :, 1] = np.minimum(u[:, :, 1], max(0.0, float(speed_cap)))
        X, Y, PSI, V = self._rollout(state, u, dt_c, steer0)
        cost = self._cost(X, Y, PSI, V, u, obstacles, lateral_offset, speed_cap, dt_c, lane)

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

        if hard_stop:
            self.u_nom[:, 1] = np.minimum(self.u_nom[:, 1], max(0.0, float(speed_cap)))
        steer = float(np.clip(self.u_nom[0, 0], -cfg.delta_max, cfg.delta_max))
        accel = float(np.clip(cfg.throttle_kp * (self.u_nom[0, 1] - state[3]),
                              cfg.a_min, cfg.a_max))

        # warm start: 1ステップ進めて末尾を複製する
        # 【返す予測は「実際に出す制御列」のものにする・2026-08-21 実車の検算で修正】
        # ここは長らく **最小コストのサンプル** X[argmin] を返していた。しかし車に
        # 出すのは重み付き平均 u_nom（さらに時間方向に平滑したもの）で、両者は別物。
        # 予測誤差を測ると「一度も指令していない軌道」と実車を比べることになる
        # （[[measurement_validity_checklist]] の「測った量が使われる量と違う」）。
        # K=1 のロールアウトを1本足すだけなので計算量は無視できる。
        PX, PY, _PSI, _V = self._rollout(state, self.u_nom[None, :, :], dt_c, steer0)
        pred = np.stack([PX[0], PY[0]], axis=1)

        # 【壁項が実際に効いているかを内部量で出す・2026-08-21】
        # 掃引ガードは「発火はしているが補正が構造的に0.20m上限で不活性」だった。
        # 同じ罠を避けるため、**実際に出す軌道**の上での壁までの余裕と、
        # 壁項が立っている（room < wall_influence）割合を毎周期記録する。
        # ⚠️ これは「壁コストが働く条件に入っているか」であって効果ではない。
        ref = self.ref
        wp_p = ref.grid.query(PX[0], PY[0])
        rpsi_p = ref.psi[wp_p]
        cte_p = (np.cos(rpsi_p) * (PY[0] - ref.y[wp_p])
                 - np.sin(rpsi_p) * (PX[0] - ref.x[wp_p]))
        ub_p = np.maximum(ref.ub[wp_p] - cfg.track_bound_clearance, cfg.bound_floor)
        lb_p = np.minimum(ref.lb[wp_p] + cfg.track_bound_clearance, -cfg.bound_floor)
        room = np.minimum(ub_p - cte_p, cte_p - lb_p)
        # ⚠️ 当初は「room < wall_influence の割合」を出していたが、harness の陽性対照で
        #    **常に 100%** になった（地平2.6秒のどこか1点は必ず 1.5m 以内に入る）＝
        #    飽和して弁別しない。掃引ガードの診断レイが上限に貼り付いていたのと同型。
        #    動く量（余裕そのものと、許容を割り込む深さ）に置き換える。
        self.last_diag = dict(
            room_min=float(room.min()),
            room_now=float(room[0]),
            tight=float(np.mean(room < 0.5)),     # 地平のうち余裕0.5m未満の割合
            bound_over=float(np.mean(room < 0.0)))
        self.u_nom = np.vstack([self.u_nom[1:], self.u_nom[-1:]])
        return steer, accel, pred
