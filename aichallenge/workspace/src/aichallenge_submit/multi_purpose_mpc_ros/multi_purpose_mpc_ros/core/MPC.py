import logging
import math
import time
from typing import Tuple
import numpy as np
import osqp
from scipy import sparse
import matplotlib.pyplot as plt

logger = logging.getLogger(__name__)

# Colors
PREDICTION = '#BA4A00'

##################
# MPC Controller #
##################

class MPC:
    def __init__(self, model, N, Q, R, QN, StateConstraints, InputConstraints,
                 ay_max, max_steering_rate, wp_id_offset, use_obstacle_avoidance, use_max_kappa_pred=True):
        """
        Constructor for the Model Predictive Controller.
        :param model: bicycle model object to be controlled
        :param N: time horizon | int
        :param Q: state cost matrix
        :param R: input cost matrix
        :param QN: final state cost matrix
        :param StateConstraints: dictionary of state constraints
        :param InputConstraints: dictionary of input constraints
        :param ay_max: maximum allowed lateral acceleration in curves
        :param wp_id_offset: offset for waypoint id to consider control delay
        :param use_obstacle_avoidance: flag to enable obstacle avoidance
        :param max_steering_rate: maximum allowed steering rate in rad/s
        """
        # 既存の初期化パラメータ
        self.N = N
        self.Q = Q
        self.R = R
        self.QN = QN
        self.wp_id_offset = wp_id_offset
        self.use_obstacle_avoidance = use_obstacle_avoidance
        self.model = model
        self.nx = self.model.n_states
        self.nu = 2
        self.state_constraints = StateConstraints
        self.input_constraints = InputConstraints
        self.ay_max = ay_max

        # 追加: ステアリングレート制限関連のパラメータ
        self.max_steering_rate = max_steering_rate
        self.previous_steering = 0.0  # 前回のステア角
        self._last_get_control_time = None  # get_control()の実測dt計算用

        # 追加: ay_maxによる速度制限の方式切り替え
        self.use_max_kappa_pred = use_max_kappa_pred
        # 追加: 制御遅延の速度適応補償。0 なら従来どおり wp_id_offset の固定値を使う。
        # 詳細は _init_problem() の "Consider control delay" のコメント参照。
        self.steer_delay_time = 0.0
        # 追加: 横偏差 e_y の追従目標をどこに置くか。詳細は _init_problem() の
        # "Update dynamic state constraints" のコメント参照。1.0 で従来どおり。
        self.e_y_center_blend = 1.0
        # 追加: 低速時にコーナーの外側へ寄せる量。0.0 で無効＝従来と完全に同一。
        # 詳細は _init_problem() の "低速時の外側寄せ" のコメント参照。
        self.low_speed_widen = 0.0
        self.widen_v_lo = 2.0
        self.widen_v_hi = 5.0
        self.widen_kappa_th = 0.06
        # 壁側の境界までの余裕がこの値[m]未満のときだけ寄せる。0.0 で「余裕で
        # ゲートしない」＝旧挙動。実測（クラウド11走行 47,435 tick）:
        #   余裕<0.8m かつ v<5.0 → 曝露 8.5% / 壁接触の 93%(28/30) を含む /
        #   隅の余裕>1.2m の清走への発火 0.0%
        self.widen_room_m = 0.0
        # 押す先にこの距離[m]以内で他車が居たら寄せを止める。0.0 で無効。
        # low_speed_widen=0.0 なら到達しないので、既定を有効値にしておく
        # （＝寄せを有効にした人が黙ってこのゲートを失うことがない）。
        self.widen_rival_guard_m = 2.0
        # スラック（コリドー違反を許す代わりに代償を払う）。0 で無効＝従来と同一。
        #
        # 【単位は Q[e_y] の倍率・2026-08-03 実測で修正】当初これは**絶対値**の
        # コスト係数だった。bt_navigator が 100000 を配ったところ、車はコリドーを
        # 常時 0.6m 破って壁に当たり続け、後退221回・脱出20サイクル・参照線から
        # 5.35m 外れてピットインした（基準は後退16回・3周完走）。
        #
        # 理由は損得勘定である。追従コストは二次 Q[e_y]*(e_y-目標)^2、スラックの
        # 代償は線形 w*s なので、破る/破らないの分岐点は
        #     2 * Q[e_y] * δ = w   →   δ = w / (2*Q[e_y])
        # 実測の Q[e_y]=1e6 に対し w=61350 では δ=0.031m。**目標が3cm はみ出せば
        # 破るほうが安い**ので、コーナーでは常時上限まで使い切る。
        #
        # そもそも bt_navigator は Q を知らない。コスト行列のスケールを知らない
        # ノードが、そのコストと直接比較される絶対値を決める構造が誤りだった。
        # ここでは **Q[e_y] の倍率**として受け取り、掛けるのは MPC の仕事にする。
        #   倍率 1  → 分岐点 0.50m（まだ緩い）
        #   倍率 4  → 分岐点 2.0m（コリドー半幅相当。ほぼ実行不能時のみ）
        #   倍率 10 → 事実上「解けないときだけ」＝本来のスラックの使い方
        self.slack_q_scale = 0.0
        # 【探索幅の制限（ギャップ追従）・2026-08-07】横方向の探索を、いまの e_y を
        # 中心にした ±search_band[m] の帯に閉じ込める。0.0 で無効＝従来と完全に同一。
        #
        # なぜ要るか: コリドー [lb, ub] はコース幅そのもの（実測 4.5〜9m）で、MPC は
        # 毎tick その全幅を横方向の探索空間として持っている。xr[e_y] の目標が
        # e_y_center_blend=1.0 で「走路中心」に置かれているため、車がレースラインで
        # 中心から 2m 外れている場面では **12m 先までに 2m 横移動する**計画を毎tick
        # 立て直すことになる。他車が居る場面ではこれが「大回りして避ける」挙動になり、
        # 隙間を抜けるのではなく隙間を諦める方向に働く。
        #
        # 帯は毎tick いまの e_y に貼り直されるので、車が横へ移動できなくなるわけでは
        # ない（後退ホライズンなので tick ごとに中心がついてくる）。1ホライズン内での
        # 横移動量に上限を課すだけで、効果は「ふらつかずに今いる隙間を保つ」。
        self.search_band = 0.0
        # 帯とコリドーの共通部分がこの幅[m]を下回るステップは、帯を諦めて元の
        # コリドーに戻す。車がコリドーの縁より外に居る（脱出中・接触直後など）と
        # 共通部分が空になり、そのまま渡すと QP が実行不能になるため。
        self.search_band_min_width = 0.2
        # 【他車の縁だけ余裕を絞る・2026-08-07】隙間の縁が他車由来のとき safety_margin に
        # 掛ける倍率。1.0（既定）で従来と完全に同一。理由は
        # reference_path.subtract_obstacles() の docstring 参照。
        # ⚠️ 倍率にしてあるので、get_control() の実行不能時リトライで safety_margin を
        #    5段階に緩める処理が他車側にも比例して効く。
        self.rival_margin_scale = 1.0
        # 他車の予測位置 [(cx, cy, r), ...]。mpc_controller が V2X 受信のたびに差し替える。
        # 空なら subtract_obstacles は呼ばれず、コリドーは静的値のまま＝従来と同一。
        self._rivals = []
        # 箱制約側をどれだけ外へ逃がすか[m]（＝違反の許容上限の外枠）。
        self.slack_hard_extra = 0.6
        # 1ステップあたりの違反量の上限[m]。
        self.slack_max = 0.6
        # スラックが実際どれだけ使われたかの観測（飽和しているかを見る）。
        self._slack_peak = 0.0
        self._slack_used_ticks = 0
        self._slack_total_ticks = 0
        # 【内訳の計測・2026-08-08】exexution_stats の "control" は get_control() を
        # まとめて1つで測っており、**中で何に時間を使っているかが分からなかった**。
        # 実測(race47)では control が中央値22.4ms／ある区間は平均122.6ms・最大232.3ms
        # と10倍に跳ねるのに、原因が QP の構築か求解か再試行かを切り分けられない。
        # get_control() は
        #     前処理(get_current_waypoint/t2s) -> _init_problem(QPを組む) -> solve()
        #     -> 解が不健全なら _init_problem+solve を最大5回やり直す
        # という構造で、最悪 6回ぶんの構築と求解が1tickに入る。ここを分けて数える。
        # 単位は秒。tick ごとに reset_timing() で 0 に戻し、消費側が読み取る。
        self._t = {"pre": 0.0, "init": 0.0, "solve": 0.0, "relax": 0.0,
                   "setup": 0.0, "lin": 0.0, "asm": 0.0, "post": 0.0}
        self._n_init = 0      # このtickで QP を組んだ回数
        self._n_solve = 0     # このtickで QP を解いた回数
        # osqp の疎構造の再利用（_setup_or_update 参照）。
        self._osqp_shape = None
        self._osqp_P_ptr = None
        self._osqp_P_idx = None
        self._osqp_A_ptr = None
        self._osqp_A_idx = None
        # 疎行列の定数部分のキャッシュ（_init_problem 参照）。N をキーにする。
        self._asm_cache = {}
        self._n_setup = 0     # 記号解析からやり直した回数（累積）
        self._n_update = 0    # 値だけ更新した回数（累積）
        # 既存の初期化
        self.current_prediction = None
        self.infeasibility_counter = 0
        self.last_solved_wp_id = 0
        self.current_control = np.zeros((self.nu*self.N))
        self.optimizer = osqp.OSQP()

        # 【常に前計算する・2026-08-07】ここは以前 `if not use_obstacle_avoidance` で
        # 囲まれていた。障害物回避を使う構成では毎tickレイキャストするので静的値が
        # 不要だったため。その経路（update_path_constraints）を削除し、コリドーは
        # **常に**この静的値から始めて他車ぶんを引く方式にしたので、囲みを外す。
        # ⚠️ 外し忘れると use_obstacle_avoidance=true で path_constraints が空のまま
        #    _init_problem の添字参照が落ちる。
        self.model.reference_path.update_simple_path_constraints(
            N,
            self.model.safety_margin)

    def update_v_max(self, v_max: float):
        self.input_constraints['umax'][0] = v_max

    def update_ay_max(self, ay_max: float):
        self.ay_max = ay_max

    def update_wp_id_offset(self, wp_id_offset: int):
        self.wp_id_offset = wp_id_offset

    def update_steer_delay_time(self, steer_delay_time: float):
        self.steer_delay_time = steer_delay_time

    @staticmethod
    def _solution_is_sane(control_signals) -> bool:
        """解が使える大きさかを見る。

        OSQP は primal infeasible / unbounded のとき例外を投げず、NaN あるいは
        **巨大な有限値**を返す。後者は isfinite も「全要素が非ゼロ」も通ってしまい、
        そのまま publish されて mpc_controller ごと落ちていた（2026-08-02 実測）。
        閾値は桁で取る。「物理的に妥当な範囲」で弾くと、範囲外だが発散ではない解まで
        捨ててしまい制御が止まる（2026-08-02 実測、mpc_controller の MAX_SANE_* 参照）。
        """
        if control_signals is None or len(control_signals) == 0:
            return False
        arr = np.asarray(control_signals, dtype=float)
        return bool(np.all(np.isfinite(arr)) and np.all(np.abs(arr) < 1e6))

    def update_slack_weight(self, scale: float, hard_extra: float = None,
                           slack_max: float = None):
        """コリドー違反の代償を更新する。単位は **Q[e_y] の倍率**（無次元）。

        レースでは相手の動きで結果が変わる。**固定値にしてはいけない**。
        相手の動きが読めている（予測が当たっている）ときは近づいてよいので安く、
        読めないときは離れるべきなので高くする。呼び出し側 (bt_navigator) が
        相手の読めなさとこの先のコース幅から決めて配る。

        ⚠️ 絶対値ではなく倍率であること。理由は __init__ のコメント参照
        （絶対値で配って車がコース外へ出た実測がある）。
        """
        self.slack_q_scale = max(0.0, float(scale))
        if hard_extra is not None:
            self.slack_hard_extra = max(0.0, float(hard_extra))
        if slack_max is not None:
            self.slack_max = max(0.0, float(slack_max))

    def update_e_y_center_blend(self, e_y_center_blend: float):
        self.e_y_center_blend = float(np.clip(e_y_center_blend, 0.0, 1.0))

    def update_low_speed_widen(self, widen: float = None, v_lo: float = None,
                               v_hi: float = None, kappa_th: float = None,
                               room_m: float = None,
                               rival_guard_m: float = None):
        if widen is not None:
            self.low_speed_widen = max(0.0, float(widen))
        if v_lo is not None:
            self.widen_v_lo = max(0.0, float(v_lo))
        if v_hi is not None:
            self.widen_v_hi = max(self.widen_v_lo + 1e-3, float(v_hi))
        if kappa_th is not None:
            self.widen_kappa_th = max(0.0, float(kappa_th))
        if room_m is not None:
            self.widen_room_m = max(0.0, float(room_m))
        if rival_guard_m is not None:
            self.widen_rival_guard_m = max(0.0, float(rival_guard_m))

    def update_search_band(self, band: float = None, min_width: float = None):
        if band is not None:
            self.search_band = max(0.0, float(band))
        if min_width is not None:
            self.search_band_min_width = max(0.0, float(min_width))

    def update_rival_margin_scale(self, scale: float):
        self.rival_margin_scale = float(np.clip(scale, 0.0, 1.0))

    def update_rivals(self, rivals):
        """他車の予測位置を差し替える。rivals: [(cx, cy, radius), ...]

        ⚠️ 参照を持つだけ。呼び出し側は毎回新しいリストを渡すこと（in-place で
        書き換えると制御ループの途中で中身が変わる）。
        """
        self._rivals = rivals or []

    def update_N(self, N: int):
        """ホライズン長を走行中に変更する。

        _init_problem() は毎tick self.N から QP を組み直すので N 自体は差し替えられるが、
        current_control の長さが nu*N に依存している点に注意が必要。_init_problem() は
        current_control から kappa_pred を N 個作って kappa_pred[n] (n < N) を参照するため、
        N を増やしたまま前回の短い current_control を使うと最初の1tickで IndexError になる。
        解が1回通れば current_control は新しい N の長さで上書きされるので、ここで
        リサイズしておけば足りる（増分は0埋め＝直進予測とみなす）。
        """
        N = int(N)
        if N == self.N or N < 1:
            return
        old = np.asarray(self.current_control).ravel()
        new = np.zeros(self.nu * N)
        new[:min(len(old), len(new))] = old[:min(len(old), len(new))]
        # 【代入順序】先に配列、後から N。逆にすると「N は新しいが配列は古い（短い）」
        # という状態が一瞬でも見え、_init_problem の kappa_pred[n:] が空になって落ちる。
        # この順序なら見えるのは「配列は新しい（長い）が N は古い」＝安全側だけ。
        # なお _init_problem 側でも長さを N に揃えており、そちらが最終的な保証。
        self.current_control = new
        self.N = N

        # 【経路側の制約も作り直す】path_constraints は N 個ぶんの上下限を持つ配列で、
        # __init__ で当時の N を使って生成されている。N だけ差し替えると
        #   ValueError: could not broadcast input array from shape (20,) into shape (30,)
        # で _init_problem の xmin_dyn[self.nx::self.nx] = lb が落ちる（実測）。
        # 【常に作り直す・2026-08-07】旧レイキャスト経路を削除し、コリドーは常に
        # この静的値から始まるようになったので use_obstacle_avoidance で分岐しない。
        self.model.reference_path.update_simple_path_constraints(
            N, self.model.safety_margin)

    def update_Q(self, Q: np.ndarray):
        self.Q = Q

    def update_R(self, R: np.ndarray):
        self.R = R

    def update_QN(self, QN: np.ndarray):
        self.QN = QN

    def _setup_or_update(self, P, q, A, l, u):
        """QP をソルバへ渡す。

        【値だけ更新する経路は撤去した・2026-08-08 実測で差し戻し】
        毎tick `osqp.OSQP()` を作り直して `setup()` するのが冗長に見えたので、
        疎構造が変わらないことを利用して update(Px=, Ax=, q=, l=, u=) で値だけ
        渡す実装にした。**これは誤りだった。**

        OSQP は P を **上三角だけ** 内部に保持する。setup(P=対称行列) で渡すと
        triu を抽出するので、update(Px=P.data) にフル行列の data を渡すと
        内部の並びと対応が合わず、**まったく別の問題を解く**。
        単体で確認した実測:
            P.nnz=848 / P の上三角の nnz=439
            解の最大差 2.143e+09（setup 経路と update 経路の比較）
        実走ではこれが Lap1 59.9秒（基準40.7秒）と脱出の連発として現れた。

        そもそも setup は内訳の実測で **0.1〜0.4ms** しか使っておらず、
        ボトルネックではなかった（重いのは疎行列を組み立てる asm で 4〜6ms）。
        利得がほぼ無いのにこの種の壊れ方をするので、素直に毎tick setup する。

        正しく直すなら Px には sparse.triu(P, format='csc').data を渡し、
        疎構造の照合も triu 側で行う必要がある。やるなら scripts/mpc_isolated.py
        で setup 経路との解の一致を必ず確認すること。
        """
        self.optimizer = osqp.OSQP()
        self.optimizer.setup(P=P, q=q, A=A, l=l, u=u, verbose=False)
        self._n_setup += 1

    def reset_timing(self):
        """tick の先頭で内訳の計測を0に戻す。"""
        for k in self._t:
            self._t[k] = 0.0
        self._n_init = 0
        self._n_solve = 0

    def timing_snapshot(self):
        """内訳[ms]と回数を返す。消費側（mpc_controller）がログに出す。"""
        out = {k: v * 1e3 for k, v in self._t.items()}
        out["n_init"] = self._n_init
        out["n_solve"] = self._n_solve
        out["n_setup"] = self._n_setup
        out["n_update"] = self._n_update
        return out

    def _timed_init_problem(self, N, safety_margin, bucket="init"):
        t0 = time.perf_counter()
        self._init_problem(N, safety_margin)
        self._t[bucket] += time.perf_counter() - t0
        self._n_init += 1

    def _timed_solve(self, bucket="solve"):
        t0 = time.perf_counter()
        dec = self.optimizer.solve()
        self._t[bucket] += time.perf_counter() - t0
        self._n_solve += 1
        return dec

    def _init_problem(self, N, safety_margin):
        """
        Initialize optimization problem for current time step with steering rate constraints.
        """
        # 既存の制約設定
        umin = self.input_constraints['umin']
        umax = self.input_constraints['umax']
        xmin = self.state_constraints['xmin']
        xmax = self.state_constraints['xmax']

        # Precompute common terms
        nx_N = self.nx * (N + 1)
        nu_N = self.nu * N

        # LTV System Matrices
        A = np.zeros((nx_N, nx_N))
        B = np.zeros((nx_N, nu_N))

        # Reference vector
        ur = np.zeros(nu_N)
        xr = np.zeros(nx_N)
        uq = np.zeros(N * self.nx)

        # Dynamic constraints
        xmin_dyn = np.kron(np.ones(N + 1), xmin)
        xmax_dyn = np.kron(np.ones(N + 1), xmax)
        umax_dyn = np.kron(np.ones(N), umax)

        # Get curvature predictions
        kappa_pred = np.tan(np.append(np.array(self.current_control[3::self.nu]), self.current_control[-1])) / self.model.length
        # 【長さをNに揃える・2026-07-28】kappa_pred の要素数は current_control の長さ
        # （=前回解の nu*N）から決まる一方、下のループは「今の」N 回まわる。N を走行中に
        # 変更できるようにしたことで両者がずれうるようになり、実際に
        #   ValueError: zero-size array to reduction operation maximum
        # で mpc_controller が落ちた（kappa_pred[n:] が空になる）。update_N() 側で
        # current_control をリサイズしてはいるが、パラメータ更新と制御ループが別の
        # タイミングで走る以上、ここで長さを保証しておくのが確実。
        # 足りない分は最後の値で埋める（＝その先も同じ曲率が続くとみなす保守側）。
        if len(kappa_pred) < N:
            pad = kappa_pred[-1] if len(kappa_pred) > 0 else 0.0
            kappa_pred = np.append(kappa_pred, np.full(N - len(kappa_pred), pad))
        elif len(kappa_pred) > N:
            kappa_pred = kappa_pred[:N]

        # Consider control delay
        #
        # 【速度適応・2026-07-28】wp_id_offset は「制御遅延ぶん先の点を見る」ための補正だが、
        # 遅延は時間で効くのに補正が固定の点数（＝距離）になっている。resolution=0.6m で
        # wp_id_offset=2 なら常に1.2m先を見るということで、AWSIMの steerDelayTime=0.1s を
        # 距離に直すと：
        #    5m/s(ヘアピン) -> 0.5m 相当(offset 0.8) / 14m/s(最速区間) -> 1.4m 相当(offset 2.3)
        # 固定値2は約12m/sの地点でだけ正しく、低速域では過剰に先を見て舵を切りすぎ、
        # 高速域では補償が足りない。steer_delay_time > 0 のとき、現在速度から
        #    offset = round(v * steer_delay_time / resolution)
        # を毎tick求める。0 のとき（既定）は従来どおり固定値のままで挙動は一切変わらない。
        # current_control は [v0, delta0, v1, delta1, ...] の並び（nu=2）。偶数番目が
        # 速度なので、先頭が「今まさに出している速度指令」にあたる。TemporalState は
        # (x, y, psi) しか持たず速度を含まないため、ここから取るのが最も素直。
        v_now = 0.0
        if self.current_control is not None and len(self.current_control) > 0:
            v_now = max(0.0, float(self.current_control[0]))
        if v_now <= 0.0:
            # 初回tickなど指令がまだ無いときは、その地点の目標速度で代用する。
            v_now = float(self.model.reference_path.get_waypoint(self.model.wp_id).v_ref)

        if self.steer_delay_time > 0.0:
            resolution = self.model.reference_path.resolution
            dynamic_offset = int(round(v_now * self.steer_delay_time / max(resolution, 1e-6)))
            # 固定値を上限にはしない（高速域では2を超えるのが正しい）が、暴走を防ぐため
            # ホライズンの半分までに制限する。
            self.model.wp_id += max(0, min(dynamic_offset, self.N // 2))
        else:
            self.model.wp_id += self.wp_id_offset

        # 参照経路そのものの曲率（符号つき、左旋回が正）をホライズンぶん集める。
        # kappa_pred は「直前の解の舵角」から作った予測なので、道の曲がり方を見たい
        # 用途（低速時の外側寄せ）には参照側のこちらを使う。
        kappa_ref_arr = np.zeros(N)

        # Iterate over horizon
        _t_lin = time.perf_counter()
        for n in range(N):
            # Get waypoint information
            current_waypoint = self.model.reference_path.get_waypoint(self.model.wp_id + n)
            next_waypoint = self.model.reference_path.get_waypoint(self.model.wp_id + n + 1)
            delta_s = next_waypoint - current_waypoint
            kappa_ref = current_waypoint.kappa
            kappa_ref_arr[n] = kappa_ref

            # Clip reference velocity
            v_ref = np.clip(current_waypoint.v_ref, self.input_constraints['umin'][0], self.input_constraints['umax'][0])

            # Compute LTV matrices
            f, A_lin, B_lin = self.model.linearize(v_ref, kappa_ref, delta_s)
            A[(n+1) * self.nx: (n+2)*self.nx, n * self.nx:(n+1)*self.nx] = A_lin
            B[(n+1) * self.nx: (n+2)*self.nx, n * self.nu:(n+1)*self.nu] = B_lin

            # Set reference
            ur[n*self.nu:(n+1)*self.nu] = [v_ref, kappa_ref]
            uq[n * self.nx:(n+1)*self.nx] = B_lin.dot([v_ref, kappa_ref]) - f

            # Constrain maximum speed based on curvature
            if self.use_max_kappa_pred:
                max_kappa_pred = np.max(np.abs(kappa_pred[n:]))
                vmax_dyn = np.sqrt(self.ay_max / (np.abs(max_kappa_pred) + 1e-12))
            else:
                vmax_dyn = np.sqrt(self.ay_max / (np.abs(kappa_pred[n]) + 1e-12))
            umax_dyn[self.nu*n] = min(vmax_dyn, umax_dyn[self.nu*n])

        # Update path constraints
        # 【ギャップ追従・2026-08-07】コリドーは常に「起動時に前計算した静的な壁」から
        # 始め、他車が居ればそのぶんを解析的に引く。
        # 占有格子を毎tickレイキャストする update_path_constraints() は削除した
        # （壁については静的値と同じ答えを19倍の費用で出しており、かつ隙間が2本に
        #  割れると他車を含むコリドーを返す欠陥があった。core/reference_path.py の
        #  subtract_obstacles() の docstring に実測値）。
        ref_wp_id = (self.model.wp_id + 1) % len(self.model.reference_path.path_constraints[0])
        # ⚠️ copy が要る。path_constraints は前計算した配列そのもので、下の margin 調整も
        #    subtract_obstacles も書き換えを行う。ビューのまま渡すと**キャッシュを破壊**し、
        #    以後そのwaypointのコリドーが永久にずれる。
        ub = np.array(self.model.reference_path.path_constraints[0][ref_wp_id], dtype=float)
        lb = np.array(self.model.reference_path.path_constraints[1][ref_wp_id], dtype=float)
        self.model.reference_path.border_cells.current_wp_id = ref_wp_id

        # Update safety margin if provided as argument and different from current value
        if self.model.safety_margin != safety_margin:
            safety_margin_diff = safety_margin - self.model.safety_margin
            ub -= safety_margin_diff
            lb += safety_margin_diff

            infeasible_index = ub < lb
            ub[infeasible_index] = 0.0
            lb[infeasible_index] = 0.0

        # 他車ぶんを引く。V2X から円のまま受け取っているので格子は要らない。
        if self.use_obstacle_avoidance and self._rivals:
            if self.search_band > 0.0:
                e_y_now = float(self.model.spatial_state.e_y)
                band = (e_y_now - self.search_band, e_y_now + self.search_band)
            else:
                band = None
            ub, lb = self.model.reference_path.subtract_obstacles(
                ref_wp_id, len(ub), ub, lb, self._rivals,
                safety_margin, self.rival_margin_scale, band)

        # 【長さをNに揃える・2026-07-28】path_constraints は生成時の N の長さで作られた
        # 配列であり、N を走行中に変更できるようにしたことで「今の N」とずれうる。
        # update_N() 側で作り直してはいるが、self.N の代入と作り直しの間に制御ループが
        # 走ると不整合が見え、実測で
        #   ValueError: could not broadcast input array from shape (20,) into shape (30,)
        # として mpc_controller が停止した（制御が止まるので後退も追い越しもできなくなる）。
        # どちらの順序でも逆向きのずれが起きうるため、ここで長さを保証するのが確実。
        # 足りない分は最後の値で埋める（その先も同じ幅が続くとみなす）。
        def _fit_to_horizon(arr):
            arr = np.asarray(arr, dtype=float).ravel()
            if len(arr) == N:
                return arr
            if len(arr) > N:
                return arr[:N]
            pad = arr[-1] if len(arr) > 0 else 0.0
            return np.append(arr, np.full(N - len(arr), pad))
        ub = _fit_to_horizon(ub)
        lb = _fit_to_horizon(lb)

        # 【探索幅の制限（ギャップ追従）・2026-08-07】
        # コリドーを、いまの e_y を中心にした ±search_band の帯と交差させる。
        # ⚠️ search_band = 0.0（既定）なら何もしない＝従来と完全に同一。
        # ⚠️ ここは xmin_dyn/xmax_dyn への代入より **前** でなければならない。
        #    後段の xr[e_y]（追従目標）もスラックの soft_lb/soft_ub も、この lb/ub から
        #    作られる。目標だけ帯の外に残ると「行けない場所を狙う」QP になる。
        # ⚠️ 帯は毎tick いまの e_y に貼り直される。1ホライズン(N*resolution=12m)内での
        #    横移動量を縛るだけで、複数tickをまたげば車はどこへでも行ける。
        # 素の（帯を掛ける前の）境界を残す。低速寄せの向きと余裕ゲートは
        # 「実際の壁までの余裕」で決めなければならず、帯を掛けた後の lb/ub は
        # いまの e_y を中心に貼り直された値なので使えない（帯が無傷な区間では
        # 中点が e_y そのものになり、余裕が常に search_band に見えてしまう）。
        ub_raw = np.asarray(ub, dtype=float).copy()
        lb_raw = np.asarray(lb, dtype=float).copy()

        if self.search_band > 0.0:
            e_y_now = float(self.model.spatial_state.e_y)
            band_lb = np.maximum(lb, e_y_now - self.search_band)
            band_ub = np.minimum(ub, e_y_now + self.search_band)
            # 共通部分が潰れるのは、車がコリドーの縁より外に居るとき（脱出中・接触直後）。
            # そのステップだけ帯を諦めてコリドーに戻す。安全側が勝つべき場面なので、
            # 帯を優先して QP を実行不能にしてはいけない。
            keep = (band_ub - band_lb) >= self.search_band_min_width
            lb = np.where(keep, band_lb, lb)
            ub = np.where(keep, band_ub, ub)

        # Update dynamic state constraints
        xmin_dyn[0] = xmax_dyn[0] = self.model.spatial_state.e_y
        xmin_dyn[self.nx::self.nx] = lb
        xmax_dyn[self.nx::self.nx] = ub

        # 【横偏差の追従目標・2026-08-01】ここは長らく `(lb + ub) / 2` ＝ 占有格子から測った
        # 左右の壁の中点だった。参照経路が走路の中央にある前提の設計で、レースラインでも
        # 追い越しでずらした経路でも成り立たない。
        #
        # 特に致命的なのは追い越し。bt_navigator が経路を L だけ横へずらすと
        # ReferencePath._adopt_width_from が余地を ub = ub_src - L, lb = lb_src - L と
        # 正しく付け替えるので、目標を元の参照線の座標系に戻すと
        #     L + (ub + lb)/2 = L + (ub_src + lb_src)/2 - L = (ub_src + lb_src)/2
        # となり **L が代数的に完全に相殺される**。何メートルずらしても横方向の目標は
        # 1mm も動かない。実測(run 20260729-233833)の「軌道の比率1.00 に対し車の比率0.06、
        # 相関 -0.26」はこれが原因で、逆相関はずらすほど経路基準の目標 e_y が -L 側へ
        # 動くため。オフセットが実現するのは ub<lb でコリドーが 0 に潰れたときだけ、
        # つまり最も危険な場面に限られていた。
        #
        # レースライン追従にも効く。目標が壁の中点である限り、車は最適化した
        # traj_mincurv_opt2 を横方向には一度も追っていない（曲率と v_ref 経由でしか
        # 効いていない）。
        #
        # 0.0 = 参照線（＝publish された経路）を追う / 1.0 = 従来どおり走路中心。
        # コリドー [lb, ub] へのクリップは残すので、参照線が壁に safety_margin より
        # 近い区間では自動的に安全側へ寄る。1.0 で旧挙動に完全一致する
        # （lb <= mid <= ub なのでクリップは無効化される）。
        # 【低速時の外側寄せ・2026-08-04】
        # レースライン traj_mincurv_opt2 は各コーナーの頂点で内側の壁ぎりぎり
        # （占有格子で 1.75m ＝最適化時の下限）を通る。高速で通るぶんには車が外へ
        # 逃げるので当たらないが、低速では横滑りが出ないぶん車は線を正確になぞり、
        # そのままイン側の壁へ寄る。
        #
        # 実測（最新レース rosbag2_autoware(24).mcap, 6周）:
        #   v>5m/s での各コーナー最接近は 1.14〜2.02m でイン/アウトが混ざる。
        #   全速度での最接近は T1〜T8 の 8個すべてがイン側で 0.57〜1.08m まで詰まり、
        #   そのときの速度は 1.26〜3.52m/s。つまり壁に近づくのは低速のときだけ。
        #
        # 対処: 曲率が widen_kappa_th を超えるコーナーで、速度が widen_v_hi を
        # 下回るほど目標を外側（旋回方向と逆）へずらす。widen_v_lo 以下で最大。
        # ⚠️ low_speed_widen = 0.0（既定）なら bias は恒等的に 0 で従来と完全に同一。
        # ⚠️ コリドー [lb, ub] へのクリップは外側にも効くので、外に寄せすぎて
        #    アウト側の壁に当たることはない（余地が無ければ寄らないだけ）。
        if self.low_speed_widen > 0.0:
            ramp = (self.widen_v_hi - v_now) / (self.widen_v_hi - self.widen_v_lo)
            scale = self.low_speed_widen * float(np.clip(ramp, 0.0, 1.0))
            in_corner = np.abs(kappa_ref_arr) > self.widen_kappa_th

            # 【向きは曲率でなく実際に近い境界から決める・2026-08-22 実測で修正】
            # 元の実装は bias = -sign(kappa) * scale で「車はコーナーの内側に居る」
            # ことを前提にしていた。クラウド11走行で実測すると、ゲート
            # (|kappa|>0.06 かつ v<5.0) が発火している 9,358 tick のうち
            # **車が内側に居るのは 42% だけ**で、残り 58% では この bias は
            # **近い壁のほうへ押していた**。コリドーへのクリップは硬い境界の外へ
            # 出るのを止めるだけで、安全な中央から外側の境界へ寄るのは止めない。
            #
            # そこで向きを sign(素の中点 - e_y) にする。定義上つねに
            # 「いま近いほうの境界から離れる」向きになる。
            e_y_ref = float(self.model.spatial_state.e_y)
            mid_raw = (lb_raw + ub_raw) / 2.0
            direction = np.sign(mid_raw - e_y_ref)

            # 余裕でゲートする。実測（同 11走行 47,435 tick、隅4点の実クリアランス
            # で接触を数えた 30 件）:
            #   余裕<0.8m かつ v<5.0 → 曝露 8.5% / 壁の 93%(28/30) を含む /
            #   隅の余裕 >1.2m の清走への発火 **0.0%**
            # 希釈率 1/0.93^2 = 1.16 でほぼ希釈なし。widen_room_m = 0.0 なら
            # ゲートせず全域（＝旧挙動の曝露）に戻る。
            room = np.minimum(ub_raw - e_y_ref, e_y_ref - lb_raw)
            if self.widen_room_m > 0.0:
                in_corner = in_corner & (room < self.widen_room_m)

            # 寄せる量は3つで頭打ちにする。
            #  (1) scale                     … 速度ランプ後の上限
            #  (2) |素の中点 - e_y|          … 目標は決して中点を越えない。これが無いと
            #        ・e_y が中点ちょうどのとき向きが浮動小数の刻みで決まる
            #        ・全幅が 2*widen_room_m 未満の狭区間で中点でもゲートが開き、
            #          任意の向きへ scale ぶん押して **反対側の壁へ寄せてしまう**
            #  (3) widen_room_m - room       … **必要な余裕を回復するぶんだけ**。
            #        実測: 中点まで押すと 押す量 中央 0.58m、必要分のみなら 0.28m で
            #        **壁被覆は 93%(28/30) と同一**。余計に押す理由が無い。
            amount = np.minimum(scale, np.abs(mid_raw - e_y_ref))
            if self.widen_room_m > 0.0:
                amount = np.minimum(amount, np.maximum(self.widen_room_m - room, 0.0))
            bias = direction * amount * in_corner

            # 【押す先に他車が居たら止める・2026-08-22】この処置は e_y を中点側へ
            # 動かすので、そこに他車が居れば追突を増やしうる。⚠️ 現構成は
            # use_obstacle_avoidance=false でコリドーから他車が引かれていないため、
            # 中点が他車で塞がっていても lb/ub は何も知らない。
            # 実測（クラウド11走行・発火 4,054 tick）:
            #   押す先 2.5m 以内に他車が居る割合 対照(押さない) 9.6% → 処置 11.1%
            #   ＝ 処置が作る近接は **+1.5ポイント**、発火の 20.9% で目標が他車へ近づく
            # 小さいが安定側に倒すためゲートする。0.0 でゲート無効。
            if self.widen_rival_guard_m > 0.0 and self._rivals and np.any(bias):
                wp0 = self.model.reference_path.waypoints[ref_wp_id]
                ang = wp0.psi + math.pi / 2.0          # e_y>0 の向き（_compute_width と同じ規約）
                b0 = float(bias[0]) if np.ndim(bias) else float(bias)
                px = wp0.x + (e_y_ref + b0) * math.cos(ang)
                py = wp0.y + (e_y_ref + b0) * math.sin(ang)
                for cx, cy, rr in self._rivals:
                    if math.hypot(px - cx, py - cy) < self.widen_rival_guard_m + rr:
                        bias = 0.0
                        break
        else:
            bias = 0.0
        xr[self.nx::self.nx] = np.clip(
            self.e_y_center_blend * (lb + ub) / 2.0 + bias, lb, ub)

        self._t["lin"] += time.perf_counter() - _t_lin
        _t_asm = time.perf_counter()

        # 【定数部分をキャッシュする・2026-08-08 実測で追加】
        # ここは疎行列の組み立てで、実走の内訳では **通常tickの70〜80%（6〜8ms）** を
        # 占めていた（線形化ループは1.0〜1.3ms、求解は0.6〜2.0ms）。
        # ところが下記のうち N と nx,nu だけで決まるものは **毎tick同じ値**である:
        #   ・kron(eye(N+1), -eye(nx))            … 等式制約の -I 部分
        #   ・eye(nx_N + nu_N)                    … 状態と入力の箱制約
        #   ・steering_rate_matrix                … ±1 を固定位置に置くだけ
        # tick ごとに変わるのは A（線形化した状態遷移）と B（入力行列）だけ。
        # N をキーにして使い回す（circular=false のとき N は縮みうるので辞書で持つ）。
        # ⚠️ n_rate_constraints は下の境界ベクトル（lineq_rate/uineq_rate）でも使うので、
        #    キャッシュの有無に関わらず必ず定義すること。
        n_rate_constraints = N - 1
        cache = self._asm_cache.get(N)
        if cache is None:
            steering_rate_matrix = np.zeros((n_rate_constraints, nx_N + nu_N))
            for i in range(n_rate_constraints):
                # 連続する制御入力間の差分に対する係数を設定
                steering_rate_matrix[i, nx_N + self.nu*i + 1] = -1  # 現在のステア角
                steering_rate_matrix[i, nx_N + self.nu*(i+1) + 1] = 1  # 次のステア角
            cache = {
                "kron": sparse.kron(sparse.eye(N + 1), -sparse.eye(self.nx)).tocsc(),
                "A_ineq": sparse.vstack([
                    sparse.eye(nx_N + nu_N),                     # 状態と入力の基本的な制約
                    sparse.csc_matrix(steering_rate_matrix),     # ステアリングレート制約
                ], format='csc'),
            }
            self._asm_cache[N] = cache

        # Get equality matrix
        Ax = cache["kron"] + sparse.csc_matrix(A)
        Bu = sparse.csc_matrix(B)
        Aeq = sparse.hstack([Ax, Bu])

        # 制約行列の結合（定数）
        A_inequality = cache["A_ineq"]

        # 完全な制約行列
        A_full = sparse.vstack([Aeq, A_inequality], format='csc')

        # 【スラック変数・2026-08-03】横位置(e_y)のコリドー制約を
        # 「絶対に破れない制約」から「破ると高い代償を払う制約」に変える。
        #
        # なぜ要るか: 実測で追い越しモード時に safety_margin の緩和が 14回/レース
        # 発火していた。現行の対処は margin を5段階緩めて **最大5回解き直す** もので、
        # 制御周期を削る（制御周期は壁ペナルティを作る隠れ変数）。スラックなら1回で解ける。
        #
        # 構造: 決定変数を N 本増やす z' = [x, u, s]。e_y の箱制約は壁（外側の絶対線）
        # まで緩め、本来のコリドーは
        #     e_y_k - s_k <= ub_k ,  e_y_k + s_k >= lb_k ,  0 <= s_k <= s_max
        # というソフト制約として別行で課す。コストに w*s_k（+微小な二次項）を足す。
        #
        # ⚠️ slack_q_scale <= 0 なら一切構築しない（＝従来と完全に同一）。既定は 0。
        n_slack = N if self.slack_q_scale > 0.0 else 0
        if n_slack > 0:
            n_z = nx_N + nu_N
            zeros_eq = sparse.csc_matrix((A_full.shape[0], n_slack))
            A_full = sparse.hstack([A_full, zeros_eq], format='csc')
            # e_y は各ステップの状態ベクトルの先頭成分
            rows_u = np.zeros((n_slack, n_z + n_slack))
            rows_l = np.zeros((n_slack, n_z + n_slack))
            for k in range(n_slack):
                ey_idx = self.nx * (k + 1)
                rows_u[k, ey_idx] = 1.0
                rows_u[k, n_z + k] = -1.0     # e_y - s <= ub
                rows_l[k, ey_idx] = 1.0
                rows_l[k, n_z + k] = 1.0      # e_y + s >= lb
            slack_box = sparse.hstack(
                [sparse.csc_matrix((n_slack, n_z)), sparse.eye(n_slack)], format='csc')
            A_full = sparse.vstack(
                [A_full, sparse.csc_matrix(rows_u), sparse.csc_matrix(rows_l), slack_box],
                format='csc')

        # 境界制約の構築
        x0 = np.array(self.model.spatial_state[:])
        leq = np.hstack([-x0, uq])
        ueq = leq

        # 入力と状態の制約境界
        lineq_basic = np.hstack([xmin_dyn, np.kron(np.ones(N), umin)])
        uineq_basic = np.hstack([xmax_dyn, umax_dyn])

        # ステアリングレート制約の境界
        max_delta_change = self.max_steering_rate * self.model.Ts
        lineq_rate = -max_delta_change * np.ones(n_rate_constraints)
        uineq_rate = max_delta_change * np.ones(n_rate_constraints)

        # 全ての境界を結合
        l = np.hstack([leq, lineq_basic, lineq_rate])
        u = np.hstack([ueq, uineq_basic, uineq_rate])

        if n_slack > 0:
            # 箱制約側の e_y は壁（外側）まで緩める。ここを緩めないとスラックが働かない。
            soft_lb = l[len(leq):len(leq) + nx_N][self.nx::self.nx].copy()
            soft_ub = u[len(leq):len(leq) + nx_N][self.nx::self.nx].copy()
            hard = self.slack_hard_extra
            l[len(leq):len(leq) + nx_N][self.nx::self.nx] = soft_lb - hard
            u[len(leq):len(leq) + nx_N][self.nx::self.nx] = soft_ub + hard
            inf = np.inf
            l = np.hstack([l,
                           np.full(n_slack, -inf), soft_lb, np.zeros(n_slack)])
            u = np.hstack([u,
                           soft_ub, np.full(n_slack, inf),
                           np.full(n_slack, self.slack_max)])

        # コスト行列
        P_blocks = [
            sparse.kron(sparse.eye(N), self.Q),
            self.QN,
            sparse.kron(sparse.eye(N), self.R)
        ]
        if n_slack > 0:
            # 二次項は条件数を保つための微小値。効かせたいのは下の線形項のほう。
            P_blocks.append(sparse.eye(n_slack) * 1e-3)
        P = sparse.block_diag(P_blocks, format='csc')

        q = np.hstack([
            -np.tile(np.diag(self.Q.toarray()), N) * xr[:-self.nx],
            -self.QN.dot(xr[-self.nx:]),
            -np.tile(np.diag(self.R.toarray()), N) * ur
        ])
        if n_slack > 0:
            # 【ここが代償】違反量に比例した高いコスト。重みは走行中に更新される
            # （update_slack_weight。相手が読めないほど大きくする）。
            # ⚠️ 単位は Q[e_y] の倍率。ここで掛けるのが要点で、これを絶対値のまま
            # 使うと Q のスケールと釣り合わず常時コリドーを破る（__init__ 参照）。
            q_e_y = float(self.Q.toarray()[0, 0])
            q = np.hstack([q, np.full(n_slack, self.slack_q_scale * q_e_y)])

        # オプティマイザの設定
        # 【構築と setup を分けて測る・2026-08-08】ここより上が「行列を組む」、
        # 下が「osqp の記号解析と分解」。どちらが重いかで打ち手が変わる。
        self._t["asm"] += time.perf_counter() - _t_asm
        _t_setup = time.perf_counter()
        self._setup_or_update(P, q, A_full, l, u)
        self._t["setup"] += time.perf_counter() - _t_setup

    def get_control(self) -> Tuple[np.ndarray, float]:
        """
        Get control signal given the current position of the car.
        """
        nx = self.nx
        nu = self.nu

        self.reset_timing()
        _t_pre = time.perf_counter()

        self.model.get_current_waypoint()

        N = min(self.N, self.model.reference_path.n_waypoints - self.model.wp_id) \
            if not self.model.reference_path.circular else self.N

        self.model.spatial_state = self.model.t2s(
            reference_state=self.model.temporal_state,
            reference_waypoint=self.model.current_waypoint)
        self._t["pre"] += time.perf_counter() - _t_pre

        self._timed_init_problem(N, self.model.safety_margin, 'init')

        # 【制御ブロックを末尾からではなく明示的に切り出す・2026-08-03】
        # 決定変数の並びは z = [x : nx*(N+1)][u : nu*N][s : N]。スラックを有効に
        # すると末尾 N 個が s になるため、従来の dec.x[-N*nu:] は
        # **ホライズン中盤の制御とスラック値を混ぜて**取り出してしまう。
        #   ・control_signals[0],[1] が第1ステップではなく中盤の指令になる
        #   ・use_control_signals に s の 0 が混ざり np.all() が常に False になって、
        #     毎tick 緩和ループが5回空回りし制御周期を削る
        # slack_q_scale=0（既定）でも同じ値になるので、常にこちらを使う。
        u_ofs = self.nx * (N + 1)
        s_ofs = u_ofs + N * nu

        try:
            dec = self._timed_solve('solve')
            control_signals = np.array(dec.x[u_ofs:u_ofs + N*nu])
            use_control_signals = control_signals[1::2]

            # 【スラックが実際どれだけ使われたかを観測する・2026-08-03】
            # 前回は観測が無く、「飽和しているはず」という推測で原因を語るしかなかった。
            # 上限 slack_max に張り付いているかどうかが、重みが適正かの直接の証拠になる。
            if self.slack_q_scale > 0.0 and len(dec.x) >= s_ofs + N:
                s_vec = np.asarray(dec.x[s_ofs:s_ofs + N], dtype=float)
                if np.all(np.isfinite(s_vec)):
                    peak = float(np.max(s_vec))
                    self._slack_total_ticks += 1
                    if peak > 0.01:
                        self._slack_used_ticks += 1
                    self._slack_peak = max(self._slack_peak, peak)
                    if self._slack_total_ticks % 200 == 0:
                        logger.warning(
                            "🎲 スラック実測: 使用 %d/%d tick (%.0f%%), このtickの最大 %.3fm, "
                            "累計最大 %.3fm / 上限 %.2fm%s",
                            self._slack_used_ticks, self._slack_total_ticks,
                            100.0 * self._slack_used_ticks / self._slack_total_ticks,
                            peak, self._slack_peak, self.slack_max,
                            "  ⚠️上限に飽和" if self._slack_peak >= self.slack_max - 1e-3 else "")

            # 【NaN を失敗として扱う・2026-08-02 実測で修正】
            # OSQP は primal infeasible のとき例外を投げず、dec.x を **NaN で埋めて**
            # 返す。ここの判定は `np.all(use_control_signals)` ＝ 真偽値（非ゼロか）
            # だったため、NaN は真と評価されて**緩和ループに入らなかった**。
            # その NaN がそのまま publish され、
            #   AssertionError: The 'steering_tire_angle' field must be a float
            # となって 1.4秒で50回連続失敗 → mpc_controller が FATAL で終了していた。
            # 実測: ハイブリッド構成の全ランで発生（スタート直後、相手の1m後ろで
            # 停止しコリドーが潰れる場面）。落ちたランは 0〜3周・ペナルティ5〜48件、
            # 落ちなかったランは 6周完走・2〜11件。**構成の優劣ではなくこれが原因**。
            # ⚠️ isfinite だけでは足りない。OSQP は発散時に NaN ではなく巨大な
            # 有限値を返すことがあり、それは isfinite も `np.all(非ゼロ)` も通る。
            # 舵角相当(control_signals[1::2] は曲率)と速度の大きさで弾く。
            if not self._solution_is_sane(control_signals) or not np.all(use_control_signals):
                for i in range(1, 6):
                    relaxed_safety_margin = self.model.safety_margin * ((5-i) / 5.0)
                    self._timed_init_problem(N, relaxed_safety_margin, 'relax')
                    dec = self._timed_solve('relax')
                    control_signals = np.array(dec.x[u_ofs:u_ofs + N*nu])
                    use_control_signals = control_signals[1::2]

                    if self.infeasibility_counter == 0 and \
                            self._solution_is_sane(control_signals) and \
                            np.all(use_control_signals):
                        if self.last_solved_wp_id != self.model.wp_id:
                            logger.warning(
                                f"Relaxed safety margin by {relaxed_safety_margin} ({5-i}/5) to solve the problem")
                        break

            # 緩和を尽くしても有限解が得られなければ、前回の制御列を使う経路へ落とす
            # （下の except が拾う）。NaN を車へ出すよりは前回値を出し続けるほうが安全。
            if not self._solution_is_sane(control_signals):
                raise ValueError("OSQP returned an unusable solution")

            # ステア角の計算と保存
            control_signals[1::2] = np.arctan(control_signals[1::2] * self.model.length)
            v = control_signals[0]
            delta = control_signals[1]

            # ステアレートの制限を適用
            # model.Ts (= 1/control_rate, nominally 40Hz = 0.025s) is the *assumed* period,
            # not the real one. get_control() was measured at 150ms average / 591ms worst
            # case, so budgeting the steering change against a fixed 0.025s let the wheel
            # move only 1/6 - 1/24 of the commanded rate in wall-clock terms. Use the
            # measured interval instead.
            now = time.time()
            dt = (now - self._last_get_control_time) if self._last_get_control_time is not None else self.model.Ts
            self._last_get_control_time = now
            max_delta_change = self.max_steering_rate * dt
            delta = np.clip(
                delta,
                self.previous_steering - max_delta_change,
                self.previous_steering + max_delta_change
            )
            self.previous_steering = delta

            # 予測の更新
            self.current_control = control_signals
            x = np.reshape(dec.x[:(N+1)*nx], (N+1, nx))
            self.current_prediction = self.update_prediction(x, N)

            u = np.array([v, delta])
            max_delta = np.max(np.abs(control_signals[1:len(control_signals)//3*2:2]))

            if self.infeasibility_counter > (N - 1):
                logger.warning(f'Problem solved after {self.infeasibility_counter} infeasible iterations')
            self.infeasibility_counter = 0
            self.last_solved_wp_id = self.model.wp_id

        # 【(TypeError, ValueError) と書くこと・2026-08-02 修正】
        # `except TypeError or ValueError` は Python では `TypeError or ValueError`
        # を先に評価する。TypeError は真なので式全体が TypeError となり、
        # **ValueError は捕まっていなかった**。
        except (TypeError, ValueError):
            id = nu * (self.infeasibility_counter + 1)
            if id + 2 < len(self.current_control):
                u = np.array(self.current_control[id:id+2])
                max_delta = np.abs(u[1])
            else:
                u = np.array([0.0, 0.0])
                max_delta = 0.0

            self.infeasibility_counter += 1

        if self.infeasibility_counter > (N - 1) and self.infeasibility_counter % 100 == 0:
            logger.warning('No control signal computed!')

        return u, max_delta

    def update_prediction(self, spatial_state_prediction, N):
        """
        Transform the predicted states to predicted x and y coordinates.
        Mainly for visualization purposes.
        :param spatial_state_prediction: list of predicted state variables
        :return: lists of predicted x and y coordinates
        """

        # Containers for x and y coordinates of predicted states
        x_pred, y_pred = [], []

        # Iterate over prediction horizon
        for n in range(2, N):
            # Get associated waypoint
            associated_waypoint = self.model.reference_path.\
                get_waypoint(self.model.wp_id+n)
            # Transform predicted spatial state to temporal state
            predicted_temporal_state = self.model.s2t(associated_waypoint,
                                            spatial_state_prediction[n, :])

            # Save predicted coordinates in world coordinate frame
            x_pred.append(predicted_temporal_state.x)
            y_pred.append(predicted_temporal_state.y)

        return x_pred, y_pred

    def show_prediction(self, ax):
        """
        Display predicted car trajectory on the provided axis.
        :param ax: Matplotlib axis object to plot on
        """

        if self.current_prediction is not None:
            # ax.scatter(self.current_prediction[0], self.current_prediction[1],
            #            c=PREDICTION, s=5)
            ax.plot(self.current_prediction[0], self.current_prediction[1], c=PREDICTION)
