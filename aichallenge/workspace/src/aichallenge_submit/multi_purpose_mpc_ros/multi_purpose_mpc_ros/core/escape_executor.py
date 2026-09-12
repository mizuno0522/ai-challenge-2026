"""bt_navigator が決めた脱出を実行する係。追従器から独立させたもの。

なぜ分けるのか
--------------
脱出の**判断**は bt_navigator（独立ノード）が持ち、`/control/mpc/escape_command` で
「この舵角でこの向きへ」だけを伝えてくる。受け手は QP も MPPI も通さず、固定の舵角と
固定の速度を出すだけの実行係で、追従器とは何の関係も無い。

ところが実装は長らく `mpc_controller` の中にあった。そのため
「MPC を MPPI に置き換える」と復帰の実行係まで一緒に消えるので、
セレクタで両方を起動して混ぜる、という構成が要った（フラグ3つ・ノード3つ・
ミキサ1つ）。ここへ切り出したことで **1スタック＝1プロセス**になり、
`control_selector` も `/control/mppi_engaged` も `/control/escape/owns_output` も要らない。

⚠️ **中身は mpc_controller から1行も書き換えずに運んでいる**（2026-08-21）。
   宿主に依存していた3点だけをフックにした:
     ・`_escape_on_takeover(steer)` … 脱出が出力を奪った瞬間に追従器の記憶を揃える
     ・`_escape_delta_max()`        … 舵角の上限（モデル側の定数）
   宿主が用意しておくもの: `_command_pub` / `_gear_pub` / `_odom` / `_suppress_gear`

使い方:
    class MyController(EscapeExecutorMixin, Node):
        def __init__(self):
            ...
            self._init_escape()
        def _escape_delta_max(self): return self._delta_max
        def _escape_on_takeover(self, steer): ...   # 任意
        def _tick(self):
            if self._update_reverse_escape(now, pose):
                return          # 脱出が出力を握っている周期は追従器を回さない
"""

import math
from typing import Optional, Tuple

import numpy as np
import rclpy
from std_msgs.msg import Bool, Float32MultiArray
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_vehicle_msgs.msg import GearCommand
from geometry_msgs.msg import Pose2D


WEDGE_INTENT, WEDGE_WALL, WEDGE_PINCHED, WEDGE_UNKNOWN = (
    "intent", "wall", "pinched", "unknown")


def classify_wedge(cap, corner_wall, rival_near, rival_behind,
                   intent_cap_mps=0.5, wall_m=0.5, rival_m=3.0):
    """止まっている理由を 4 型に分ける（★2026-09-09）。

    ⚠️ **ROS に触らない純関数**。入力はすべて既にノードが持っている量で、
    新しいセンサは要らない。

    :param cap: 戦術層の速度上限 [m/s]。前に車が居なければ inf。
    :param corner_wall: 車体 4 隅（または 3 ディスク）の最小壁距離 [m]。不明なら None。
    :param rival_near: 最寄り他車までの中心間距離 [m]。居なければ inf。
    :param rival_behind: **後方**の他車までの中心間距離 [m]。居なければ inf。

    型と対処:
      intent  … 自分で cap を絞って止めている。**動かないのが設計どおり**なので待つ。
                これが「停止中にスタックと判定されて後退する」の正体（運営が 09-09 に名指し）。
      wall    … 隅が壁に接している。後退して向きを作り直すのが正解＝**従来どおり**。
      pinched … 他車が近い（特に後方）。**後退すると当たる**（09-03 のルール変更で
                後退中の接触は CRASH かつ後退側の過失）。距離を切り詰めるか前進へ振り替える。
      unknown … 壁も他車も遠いのに動けない。**対処が分かっていない**（race197 型・
                実測で 30%）。従来どおり後退させ、**ログに残して母数を貯める**。
    """
    if cap is not None and cap < intent_cap_mps:
        return WEDGE_INTENT
    pinched = rival_behind <= rival_m or rival_near <= rival_m
    walled = corner_wall is not None and corner_wall < wall_m
    if pinched and not walled:
        return WEDGE_PINCHED
    if walled:
        return WEDGE_WALL
    return WEDGE_UNKNOWN


class EscapeExecutorMixin:
    """脱出の実行係。ノードクラスに mix-in して使う。"""

    KP = 100.0

    # Reverse escape limits. Deliberately conservative: this drives the car blind
    # (no MPC, no path following, nothing watching what is behind), so it is bounded
    # by all three of speed, distance and time, plus a cooldown so a car that is truly
    # wedged cannot sit there shuffling back and forth for the whole race.
    # 【2026-07-28 実測で見直し】後退がほとんど効いていなかった。ログ上の実績は
    # travelled=0.50〜1.12m（多くは0.6〜0.8m）で、REVERSE_MAX_DISTANCE(2.0m)には一度も
    # 到達せず、終了理由は全て "request released"。つまり距離ではなく時間で打ち切られていた。
    # 原因は (a) bt_navigator の escape_reverse_sec が 1.0秒と短く、(b) a_max=1.0m/s^2 が
    # 弱いため停止状態から1秒では 0.5m しか下がれない、の組み合わせ。直後の前進フェーズは
    # 実測 0.00〜0.03m しか進まず元の位置へ嵌まり直していた。
    # 速度と時間上限を上げ、壁から確実に離れる距離（=距離上限側）で終わるようにする。
    # 【★後退の後方確認・2026-09-03】運営アナウンスで **後退して接触すると CRASH(P1)**
    # になった（台帳 §41）。それまで我々は**後方を一度も見ていない**:
    # `stuck_recovery._blocked_by_rival` は `0.0 < lon` ＝前方だけで、後退の前に後ろを
    # 見る処理はここにも無かった。実測（後退 59 回）でも「後方の空きへ向かったのは 0%」。
    #
    # ⚠️ **やってはいけないのは「後退を減らすこと」**。前科がある(2026-08-18):
    # 必要な後退を削って(5.1→1.6m)楔を作った。利用者の大前提も「臆病化・チキン化は負け」。
    # よってここでやるのは**距離を空いているぶんに切り詰める**だけ:
    #     許す後退距離 = 後方の相手までの中心間距離 − REAR_CONTACT_M
    # 後方に誰も居なければ従来と一字一句同じ。居るときだけ、当たる手前で止まる。
    # 切り詰めた結果 ESCAPE_REAR_MIN_M も取れないなら、**止まるのではなく前進へ振り替える**
    # （凍結は楔の作り方そのもの・[[escape_forward_gate_latches_with_heading_abort]]）。
    #
    # 既定 0.0 ＝ OFF（従来と完全に同一）。
    ESCAPE_REAR_GUARD_M = 0.0   # 後方を見る半径 [m]。0 で無効
    REAR_CONTACT_M = 1.85       # 接触が起きる中心間距離（実測・[[abeam_stall_is_contact_penalty]]）
    REAR_LAT_M = 1.3            # この横幅に居る相手だけ後方の障害とみなす
    ESCAPE_REAR_MIN_M = 0.3     # これ未満しか下がれないなら後退せず前進へ振り替える
    REVERSE_SPEED = 1.5        # m/s, magnitude (the REVERSE gear gives the direction)
    REVERSE_ACCEL = 1.37       # m/s^2, magnitude (vehicle.yaml の maxAcceleration と同値)
    # 【2026-07-29 実測でさらに見直し】上限2.0mでは壁から抜けきれず、同じ場所で
    # 後退→前進→また壁、を繰り返していた。この日のログでは後退フェーズの終了理由が
    # すべて "distance limit (2.0m)"（elapsed=2.3s）で、時間ではなく距離で頭打ちに
    # なっていたので、距離側を倍にする。2.3s で 2.0m 下がれていたので 4.0m には
    # 約4.5s かかる。時間上限と bt_navigator の escape_reverse_sec も一緒に伸ばさないと
    # 途中で "request released" / "time limit" に切られて意味が無い（3つはセット）。
    # 【2026-07-30 実測で短縮】後退にかかる時間を詰めた。まず速度側は打ち手が無い:
    # reverse_speed を 1.5 / 3.0 / 5.0、reverse_accel を 1.37 / 3.0 / 10.0 と振っても
    # 実測ピークは全ケースで 1.38〜1.39m/s に張り付いた（= 5km/h ちょうど）。AWSIM 側の
    # 後退速度上限で、vehicle.yaml にも露出していない。よって所要時間は距離でしか
    # 縮まらない（立ち上がり約2.3sで1.6m、以後 0.72s/m）。
    # 壁に嵌めての実測（debug_force_offset=3.0 で壁へ寄せ、スタック検知から計測）:
    #   4.0m: 後退3.9s / スタック検知1回で脱出
    #   3.0m: 後退2.9s / スタック検知1回で脱出   ← 採用
    #   2.5m: 後退2.9s だがスタック検知2回。抜けきれず嵌まり直す（2.0mが駄目だった件と同じ）
    # 3.0m が「1回で抜ける」下限。ここを削るなら必ず壁ハーネスで再測すること。
    REVERSE_MAX_DISTANCE = 3.0  # m
    # 距離側で終わらせるための上限。上の実測で3.0mに2.9sなので余裕を0.6sだけ持たせる。
    # ここを詰めすぎると距離ではなく時間で打ち切られ、後退が足りずに嵌まり直す。
    REVERSE_MAX_DURATION = 3.5  # s（racing.yaml の escape_reverse_sec=3.0 を途中で切らない長さ）
    # Forward half of the escape: the productive direction, so a longer leash.
    ESCAPE_FWD_SPEED = 2.0        # m/s magnitude (~7km/h)
    ESCAPE_FWD_MAX_DISTANCE = 8.0 # m
    ESCAPE_FWD_MAX_DURATION = 4.0 # s
    # 【前後を切り替える前に、最低これだけ動く・2026-08-04】
    # bt_navigator は前進/後退を同じトピックで交互に出すので、こちらは指示どおりに
    # 何度でも反転していた。負けたレース(25)の最後の125秒を測ると:
    #   ・前後の入れ替え 26回、1フェーズの継続は **中央 0.60秒 / 0.21m**
    #     （62%が1秒未満、77%が0.5m未満で反転）
    #   ・走行距離 88.8m に対し **正味の移動は 4.2m**
    #   ・前進フェーズ開始時の最寄り他車は中央36.2m、壁まで0.6m未満は7%
    #     ＝他車にも壁にも塞がれておらず、空いている場所でその場で揺れていた
    # AWSIM の後退はギア切替を伴うので、0.6秒ごとの反転はギアを切り替え続けるだけで
    # 速度が乗らない。どちらかに「動ききる」まで反転を保留する。
    # ⚠️ 両方を満たさない限り保留する（時間 **かつ** 距離）。距離だけにすると、
    # 本当に閊えていて1cmも動けない場面で永久に反転できなくなる。
    ESCAPE_MIN_PHASE_SEC = 1.5    # s
    ESCAPE_MIN_PHASE_M = 1.0      # m
    # 【前進相は「実際に前へ出てから」数える・2026-08-11 race88(敗北)の実測で追加】
    # 後退から前進へ切り替えた瞬間、車はまだ -1.38m/s（AWSIM の後退上限）で下がって
    # いる。a_max=1.37m/s^2 では速度が 0 になるまでに約1.0秒かかるので、
    # bt_navigator の前進相 2.5秒のうち実際に前へ進めるのは1.4秒しかない。
    # 実測(autoware(88).log t=218.33→220.84):
    #     Escape phase switched FWD->REV (elapsed=2.5s, travelled=**0.08m**, peak=1.38m/s)
    #     前進相の実車速が負だったサンプル 53/123 (43% ≒ 1.08秒)
    #     peak=1.38 は abs() で測った**後退の**速度。前進なら 1.39 を超えられる
    # 一方で後退相は 3.9秒で 4.26m ちゃんと下がれている。**動けないのは前進側だけ**で、
    # その結果「14秒かけて正味4.80m」＝後退ぶんしか稼げず 🏳️諦める に落ちていた
    # （race88 は9回検知して6回諦め）。[[stuck_escape_rocks_in_place]] の再発。
    # ⚠️ 上の ESCAPE_MIN_PHASE_* のガードは held = (時間 and 距離) の **AND** なので、
    #    「時間だけ使い切って何も進んでいない相」は保持されない。前進相はまさにこれ。
    # 前へ出るまでは相が始まっていないものとして起点を送る。0 で無効（従来動作）。
    #
    # 【❌ 実測で退行。既定オフに戻した・2026-08-11】
    # 狙った機構そのものは効いた（前進相の正味 0.08〜0.58m -> 1.00〜1.16m）。
    # ところが**前進相ごとに最大1.5秒の待ちが増える**ので、脱出の12秒予算に入る
    # 切り返しの回数が減り、脱出全体はかえって悪化する。
    #   ローカル2台A/B: 12秒で稼げた正味 中央 2.9m -> 1.8m
    #   クラウド        race88(OFF) 6.37周/v<0.5 18.1%/検知11・諦め 9
    #                   race89(ON)  3.27周/v<0.5 35.2%/検知23・諦め18
    # 「1相あたりの前進」を最大化しても「単位時間あたりの脱出」は改善しない、という
    # 教訓ごと残す。再挑戦するなら待ち時間を短く(<=0.7s)して同じ2指標で測ること。
    ESCAPE_FWD_LAUNCH_MAX_SEC = 0.0   # s。0 で無効。1.5 は退行したので既定に戻さないこと
    # ⚠️【実機では符号が違う・2026-09-10 運営情報】AWSIM は後退時の車輪速が**負**だが、
    #    実機は車両側が対応できておらず**正のまま**（運営が修正予定と表明）。
    #    この機構は `linear.x <= ESCAPE_FWD_LAUNCH_MPS` で「まだ前へ出ていない」を判定するので、
    #    **実機で有効にすると後退中を「前進した」と誤判定する**。既定 0.0（無効）なので
    #    現状は無害だが、**実機で ON にしてはいけない**。有効にするなら位置ベースの
    #    `fwd_progress`（相の切替が使っている符号つき前進量）に置き換えること。
    ESCAPE_FWD_LAUNCH_MPS = 0.05      # m/s。これを超えたら「前へ出た」
    # 【空振りの前進相は待たずに後退へ返す・2026-08-25】
    # 実測（クラウド run60・レース中の失点はこの1回で 13.2秒）:
    #     REV 2.9秒 **2.95m 動く**（正常）→ **FWD 2.5秒 0.24m（空振り）** → 解放
    #   run53 は FWD 2.5秒 **0.05m** ＋ 冷却で要求破棄 ＋ 2巡目で **14秒**、run56 は空振り2回 5.0秒。
    #   前進の空きが 0.00 → 1.95 → 2.80 と上がっても FWD は 2.5秒で 0.08m しか動かない。
    #   ＝「まっすぐ前に壁が無い」≠「前へ動ける」。**動ける方向は毎回 後退**だった
    #     （run60 の REV 相は 2.95/2.86/2.53/1.03m 対 FWD 相 0.24/0.08m）。
    # ⚠️ [[escape_forward_launch_wait_rejected]] の前科は「**待ちを足して**切り返し回数が
    #    減り退行した」もの。ここは逆に**待たずに切り上げる**ので切り返しは増える方向。
    #    それでも陽性対照に **エピソード当たりの切り返し回数が減っていないこと**を必ず置く。
    # ⚠️ 切り上げた前進相は「相の消費」にしない（脱出を終わらせない・冷却も置かない）。
    #    終わらせると次の後退要求が冷却で捨てられ、run53 の2巡目と同じ形になる。
    # 0.0 で無効（従来動作）。
    ESCAPE_FWD_STALL_SEC = 0.0        # s。前進相がこの秒数で
    ESCAPE_FWD_STALL_M = 0.10         # m 未満しか動いていなければ即 後退へ返す
    ESCAPE_FWD_STALL_REV_SEC = 1.5    # s。返した後、この間は BT が前進を要求しても後退を保つ
    # 【★実機のストール保護・2026-09-11 §6.6】壁に押し付けたままモーターを回し続けると実機は
    # 保護機能（ストール）が働き、**人が物理スイッチを押すまで復帰しない**＝レース中は最下位確定
    # （運営 09-11）。MPPI 側の押し付けは G（wall_cut）が切るが、**脱出の指令は G を通らない**
    # （`_publish_reverse_command` が直接 publish）。後退相は最長 3.5 s・前進相は 4.0 s、
    # 楔で両方向が塞がっていると**その全部が押し付け**になる。ここで脱出中の |v| を見張り、
    # 動けていない秒数が ESCAPE_STALL_CUT_SEC を超えたら ESCAPE_STALL_REST_SEC の間は指令を
    # 0（アクセル 0・速度 0）にして休み、休んだ後は反対方向へ返す。0.0 で無効（従来と同一）。
    # ⚠️ 相の切り替え直後は車が一瞬止まるので、切り替えのたびに数え直す（`_stall_since` を戻す）。
    ESCAPE_STALL_CUT_SEC = 0.0
    ESCAPE_STALL_REST_SEC = 2.0
    ESCAPE_STALL_V_MPS = 0.15
    # 【失敗を重ねたら遠くまで下がる・2026-08-05】
    # bt_navigator 側は失敗回数で後退時間を最大2.5倍に伸ばしているが、こちらの上限が
    # 固定(3.0m/3.5s)なので **エスカレーションが1回目から潰されていた**。実測でも
    # 後退距離が3.0mを超えた記録は race25 で1回、race26 で0回しかない。
    # 舵で向きを変えるのは逆走やスタック地獄の原因になるので（racing.yaml の
    # reverse_steer_max を 0.45→0.15 に絞った）、向きではなく距離で稼ぐ。
    # 連続して脱出に入るたびに上限を伸ばし、間が空いたらリセットする。
    # ⚠️ REVERSE_DIST_ESCALATE = 0 なら従来と完全に同一（既定は有効）。
    REVERSE_DIST_ESCALATE = 0.6       # ⚠️2026-08-26 戻した（run70 で戻し条件が発動）。理由は mppi_controller 側
    # 【9.0 から 5.0 へ・2026-08-05】遠くまで下がるほど回頭が戻ってくる。
    # Δψ = s·tan(δ)/L なので、絞ったあとの舵 0.15rad でも
    #   3.0m→24度 / 4.8m→38度 / 6.6m→53度 / 9.0m→72度
    # と増える。回頭の上限(kMaxReverseYaw=40度)が実測で効いていない
    # （race24:45 / race25:70 / race26:170 / race27:58 度）状況では、
    # 距離を伸ばすほど逆走に近づく。5.0m なら 0.15rad で約40度に収まる。
    REVERSE_DIST_CAP = 5.0            # m。これ以上は下がらない
    REVERSE_STREAK_RESET_SEC = 20.0   # 前回の脱出からこれ以上空いたら数え直す

    # 【車体基準の空きを配る・2026-08-04】
    # bt_navigator が脱出方向を決めるのに使っている「左の空き/右の空き」は
    #   room_left = (corridor_ub - margin) - ego_lat
    # で、参照線基準・先読み窓の最小値・固定マージン引き、かつ **自車の向きを見ていない**。
    # レース25の脱出中87件を占有格子の実測と比べたところ:
    #   信じた値 左 -0.19m / 右 1.56m   実測 左 8.00m(上限) / 右 5.60m
    #   物理的に広い側を当てられたのは **47%(41/87)** ＝コイン投げと同じ
    # 占有格子は他車も add_obstacles で焼き込まれているので、車体から放射状にレイを
    # 飛ばせば「壁と車を含む、いまここの空き」がそのまま出る。測るのはこちら、
    # 使うかどうかは bt_navigator が決める（判断を二重に持たないため）。
    FREE_SPACE_ANGLES_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
    # 【★後退方向を後方の空きで決める・2026-08-29】0.0 で無効（従来どおり
    # `escape_command` の舵をそのまま使う）。上位チームの `stuck_recovery` の
    # "best opening" の写し。値は使う舵の大きさ[rad]。
    # 【後退の舵の符号・導出】自転車モデル θ̇ = v·tanδ/L。後退は v<0 なので、
    # **左舵（δ>0）だと θ が減る**。θ=0（+x を向く）で後退すると車体は -x へ
    # 下がり、θ が減ると進む向きは (-x, -y) ＝ **右後ろ**。
    # ＝ **後ろ左が空いているなら舵は右（負）**。直感と逆なので註釈を残す。
    # ⚠️ 向きの推定は過去に外している（`-sign(κ)` が 58% 逆だった）。
    #    試験 `test_escape_rev_dir_*` が幾何を固定している。
    ESCAPE_REV_DIR_STEER = 0.0
    # ★楔の型の判定（2026-09-09）。0.0 で無効＝分類も抑止もしない（従来と一字一句同じ）。
    WEDGE_CLASSIFY = 0.0            # >0 で有効
    WEDGE_INTENT_CAP_MPS = 0.5      # 戦術層の cap がこれ未満なら「自分で止めた」
    WEDGE_WALL_M = 0.5              # 車体の最小壁距離がこれ未満なら「壁型」
    WEDGE_RIVAL_M = 3.0             # 他車がこれ以内なら「挟まれ型」
    # ⚠️ intent を**無期限に待たせてはいけない**。ゲート test6 型（出口が後退しかない密集）を
    #    殺す。前方車ガード（bt_navigator の kBlockedPatienceSec = 5.0）と同じ我慢時間にして、
    #    変えるのは「判定の根拠」だけにする（前に車が見えるか → 自分で止めたか）。
    WEDGE_INTENT_MAX_SEC = 5.0
    # ★M2: 後退の向き直しを**型で絞る**（2026-09-10）。空文字＝従来どおり全型に当てる。
    # 例 "wall" なら壁型のときだけ `_rev_dir_steer` が働き、他の型では一字一句従来の舵。
    # 【なぜ型で絞るか】後退の舵を殺した 08-18 の `1fffd79e` は連鎖を 87→1 に減らした
    # **正しい修正**。全型に舵を戻すとそれを捨てることになる。一方で舵が 0 だと
    # Δψ = s·tan(δ)/L = 0 ＝ **いくら下がっても向きが 1 度も戻らない**ので、
    # 壁に斜めに刺さった型（§102.16.2）だけは向き直しが要る。両立させる唯一の形。
    # ⚠️ 分類器（WEDGE_CLASSIFY）が OFF だと型が None になる。そのときは**絞らない**
    #    （＝従来どおり）。型を知らないのに抑止すると、静かに機構を殺すことになる。
    WEDGE_REV_DIR_KINDS = ""
    # 後ろ左右の差がこれ未満なら「どちらでもない」として従来の舵を使う[m]
    ESCAPE_REV_DIR_MARGIN_M = 0.5
    FREE_SPACE_MAX_M = 8.0
    FREE_SPACE_STEP_M = 0.05
    FREE_SPACE_EVERY_N = 4        # 制御周期を削らないよう間引く（40Hz なら 10Hz）
    # bt_navigator alternates reverse / forward to rock the car free, so the cooldown
    # only needs to stop gear thrash -- it must stay well below its forward_sec (2.5s)
    # or it would refuse every second half of the cycle and the car stays wedged.
    # 【2026-07-30 実測で短縮】1.0s は丸ごと停車したままの死に時間だった（実測: 後退終了
    # 221.29 → 前進開始 222.32 のあいだ車は動いていない）。用途はギアのバタつき防止だけ
    # なので、40Hz の制御周期でギア指令が確実に1回通る 0.3s で足りる。
    REVERSE_COOLDOWN = 0.3      # s before another reverse may start
    REVERSE_REQUEST_TIMEOUT = 0.5  # s without a fresh request -> stop reversing

    # ------------------------------------------------------------------
    # 宿主が実装するフック
    def _escape_delta_max(self) -> float:
        """舵角の上限[rad]。宿主のモデルが持つ値を返す。"""
        raise NotImplementedError

    def _escape_on_takeover(self, steer: float) -> None:
        """脱出が出力を奪った瞬間に呼ばれる。追従器の記憶を揃えるための穴。

        ここで何もしなくても脱出は成立する（既定は何もしない）。
        """
        return

    def _escape_pose(self):
        """odom から Pose2D を作る（脱出が要るのは x,y,theta だけ）。

        宿主が自前で pose を持っているならそれを `_update_reverse_escape` へ渡してよい。
        MPC はもともと自前の `odom_to_pose_2d` を使っているので、そのまま渡している。
        """
        p = Pose2D()
        q = self._odom.pose.pose.orientation
        p.x = self._odom.pose.pose.position.x
        p.y = self._odom.pose.pose.position.y
        p.theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return p

    def _init_escape(self) -> None:
        """脱出の状態を初期化する。宿主の __init__ から呼ぶ。"""
        # 車体基準の空き[m]。**bt_navigator の脱出が後退相の打ち切りに使う**ので、
        # 復帰を現状のまま動かすには追従器が誰であれこれを出し続ける必要がある。
        self._free_space_pub = self.create_publisher(
            Float32MultiArray, "/localization/free_space", 1)
        self._free_space_loop = 0
        self._reset_escape_state()

    def _reset_escape_state(self) -> None:
        """脱出の**状態だけ**を初期値へ戻す（publisher は作り直さない）。
        【★シーン切替で呼ぶ・2026-09-07 §83】安全ゲート all 実行はシーン間でテレポートするが
        脱出の連続回数（streak）・冷却・後退中フラグが前シーンから持ち越され、次シーンの
        発進 2 秒で「同じ場所で再発 cycle=3」の深い後退が出た（p4S4/p4S5 test4）。"""
        self._reverse_request_time: Optional[rclpy.time.Time] = None
        self._reverse_active = False
        self._reverse_started_at: Optional[rclpy.time.Time] = None
        self._reverse_start_xy: Optional[Tuple[float, float]] = None
        self._reverse_cooldown_until: Optional[rclpy.time.Time] = None
        # 空振りの前進相を後退へ返している窓（BT の要求より優先する）
        self._fwd_stall_rev_until: Optional[rclpy.time.Time] = None
        self._fwd_stall_aborts = 0        # 陽性対照: 空振りで切り上げた回数
        self._fwd_stall_saved_sec = 0.0   # 同: 待たずに済んだ秒
        self._last_rev_travelled = 0.0    # 直前の**後退**相が動いた距離[m]（冷却の判断に使う）
        self._reverse_start_yaw = 0.0     # 相の起点のヨー（前進量を符号つきで測るため）
        self._episode_start_xy = None     # 影計測: このエピソードの開始位置（戻りすぎの検出）
        self._fwd_shadow_marks = set()    # 影計測: この相で出した目盛り
        self._fwd_tz = None               # 影計測: 実車速が正へ転じた時刻
        self._fwd_tz_xy = None            # 同: そのときの位置
        self._fwd_shadow_n = 0            # 影計測: 前進相の数
        self._fwd_shadow_stall = 0        # 影計測: そのうち空振りだった数
        self._reverse_peak_speed = 0.0
        self._stall_since = None
        # ★後方確認の帳簿（陽性対照・§41）。切り詰めが一度も起きなければ機構は不活性。
        self._rear_clipped = False
        self._rear_clip_count = 0
        self._rear_flip_count = 0
        # 前進相で「実際に前へ出る」のを待つ猶予の期限（ESCAPE_FWD_LAUNCH_* 参照）。
        self._fwd_launch_until: Optional[rclpy.time.Time] = None
        # 実行中の動作がどちらの向きだったか。_escape_direction が途中で反転したことを
        # 検出して距離・時間の計測を測り直すために持つ。
        self._escape_active_direction = 0.0
        self._gear_restore_until: Optional[rclpy.time.Time] = None
        # Steering angle to hold while escaping, sent by bt_navigator (rad).
        self._reverse_steer = 0.0
        self._free_space_m = None     # 最後に測った8方向の空き[m]
        self._reverse_steer_used = 0.0   # 実際に出した後退の舵
        self.rev_dir_n = 0            # ★後方の空きで舵を決めた回数（陽性対照）
        self.rev_dir_log = ""
        # +1 drive forward, -1 reverse. bt_navigator drives both halves of the
        # rocking maneuver directly: leaving the forward half to the MPC meant its
        # steer_rate_max (0.35 rad/s, ~1.3s to reach the escape angle) ate the whole
        # forward window, and a wedged pose is exactly where its QP struggles most.
        self._escape_direction = -1.0
        # 連続で脱出に入った回数（後退距離のエスカレーションに使う）
        self._escape_streak = 0
        self._escape_last_end = None
        if getattr(self, "_gear_command", GearCommand.DRIVE) != GearCommand.DRIVE:
            try:
                self._publish_gear(GearCommand.DRIVE)   # 後退中にテレポートしたら前進ギアへ戻す
            except Exception:  # noqa: BLE001
                pass

    def _fwd_stall_should_abort(self, active_dir: float,
                                elapsed: float, fwd_progress: float) -> bool:
        """前進相が空振りしているか。**実測値で発火することを単体試験で固定してある。**

        ⚠️ 判定に使うのは**符号つきの前進量**であって、`travelled`（起点からの距離）では
           ない。後退から前進へ切り替えた直後、車はまだ -1.38m/s で下がっており
           （a_max=1.37 では速度が 0 になるまで約1.0秒。上の ESCAPE_FWD_LAUNCH の
           コメント参照）、その**後ろへの転がりが `travelled` を増やす**ので、
           距離で見ると「動いている」と誤判定する。
           実際 run60 の空振りは 2.5秒で **正味 0.24m** だが、その内訳は
           「後ろへ転がってから少し前」であり、0.8秒時点の**前進量は負**である。

        クラウドの実測（この判定式が拾うべき場面）:
            run53 FWD 2.5秒 正味 **0.05m** → 冷却で要求破棄 → 2巡目で 14秒
            run60 FWD 2.5秒 正味 **0.24m**（レース中の失点13.2秒の中身）
            run56 空振り2回 計 5.0秒
        ⚠️ 後退相には**掛けない**。後退は実測で 2.95/2.86/2.53/1.03m 動けている
           （動ける方向は毎回 後退）。両方向に掛けると閊えた車が動けなくなる。
        """
        return (self.ESCAPE_FWD_STALL_SEC > 0.0
                and active_dir > 0
                and elapsed >= self.ESCAPE_FWD_STALL_SEC
                and fwd_progress < self.ESCAPE_FWD_STALL_M)

    def _escape_command_callback(self, msg: Float32MultiArray) -> None:
        # Receiving a message at all is the request (bt_navigator only publishes while it
        # wants to reverse); the payload is the steering angle to hold, chosen by
        # bt_navigator so the nose swings back towards the course centre line. Not
        # refreshing the timestamp is what ends the maneuver, so a crashed bt_navigator
        # cannot leave the car reversing indefinitely.
        if len(msg.data) < 2:
            return
        # 【★停止保持・2026-08-30 安全ゲート 1】宿主が「停止車の直後で意図して止まっている」と
        # 判定しているあいだは脱出要求を受け付けない。gate1 では停止 1.5 秒後に🧱検知→後退が
        # 発火して「停止」と認められず（1 本目）／後退中に接触（2・3 本目）した。
        # 既定は宿主側のつまみが 0.0 で _escape_hold は常に False＝従来と同一。
        if getattr(self, "_escape_hold", False):
            return
        # 【★ピット中は脱出を受けない・2026-09-07 §82】p4S3 test3: ピット ON 直後に BT の
        # スタック検知（発進の静止 2 s）が脱出を起動し、後退 4.05 m で壁際に入り込んで以後
        # 動けず（利用者観察「バックして壁に衝突してスタック」）。ピット出口は壁 SDF 付きの
        # ピット器が低速で通す設計なので、ピット中の脱出指令は捨てる。既定 0＝従来
        # （mpc_controller には _pit_active が無く getattr で False＝不変）。
        if getattr(self, "_pit_active", False) and getattr(self, "_pit_ignore_escape", False):
            if not getattr(self, "_pit_escape_ignored_logged", False):
                self._pit_escape_ignored_logged = True
                self.get_logger().warn("🅿️ピット中の脱出指令を無視（pit_ignore_escape）")
            return
        self._reverse_request_time = self.get_clock().now()
        self._escape_direction = 1.0 if float(msg.data[0]) >= 0.0 else -1.0
        # 空振りで後退へ返した直後は、BT が前進を要求しても**窓のあいだは後退を保つ**。
        # ここで戻さないと、次の escape_command で即座に前進へ引き戻されて空振りが続く。
        if (self._fwd_stall_rev_until is not None
                and self.get_clock().now() < self._fwd_stall_rev_until):
            self._escape_direction = -1.0
        self._reverse_steer = float(msg.data[1])

    def _wedge_kind(self, pose):
        """いまの状況を 4 型に分ける。分類できなければ None（＝従来どおり）。

        宿主が持っているものだけを使う: `_last_speed_cap`（戦術層の cap）/ `_rivals`（V2X）/
        `_mppi.disc_wall_dist`（SDF）。どれが欠けても None を返して従来動作へ落ちる。
        """
        if pose is None:
            return None
        cap = getattr(self, "_last_speed_cap", None)
        # 壁: 解く器の SDF を車体 3 ディスクで引く（コストと同じ幾何）
        corner = None
        m = getattr(self, "_mppi", None)
        if m is not None and getattr(m, "_sdf", None) is not None:
            try:
                import numpy as _np
                # ★4 隅で測る（2026-09-10 修正）。ディスク版は中心線なので隅に届かず、
                #   壁型を 65%→21% に取りこぼしていた。
                d = m.corner_wall_dist(_np.array([pose.x]), _np.array([pose.y]),
                                       _np.array([float(getattr(pose, "theta", 0.0))]))
                if d is not None:
                    corner = float(_np.min(d))
            except Exception:      # noqa: BLE001
                corner = None
        near = behind = float("inf")
        yaw = float(getattr(pose, "theta", 0.0))
        c, s_ = math.cos(yaw), math.sin(yaw)
        for r in (getattr(self, "_rivals", None) or []):
            dx, dy = float(r[0]) - pose.x, float(r[1]) - pose.y
            dist = math.hypot(dx, dy)
            near = min(near, dist)
            if c * dx + s_ * dy < 0.0:
                behind = min(behind, dist)
        kind = classify_wedge(cap, corner, near, behind,
                              intent_cap_mps=self.WEDGE_INTENT_CAP_MPS,
                              wall_m=self.WEDGE_WALL_M,
                              rival_m=self.WEDGE_RIVAL_M)
        self._wedge_last = (kind, cap, corner, near, behind)
        return kind

    def _rear_gap(self, pose) -> Optional[float]:
        """真後ろ（車体座標で lon<0・|lat|<=REAR_LAT_M）に居る相手までの中心間距離。

        【ルール適合の説明・2026-09-12】ここが **V2X の後方情報を読む唯一の箇所**。用途は
        「後退（コース復帰）の前に後方の車を確認して、後退距離を切り詰める／前進へ振り替える」
        （N1）だけで、追い越しや進路妨害の判断には使わない。公式ルール（sw-class）の禁止事項
        「V2X で得た後方車両の情報で妨害」には「リバースでのコース復帰時など、安全確認のために
        後方情報を参照することは禁止しません」の但し書きがあり、罰の本文も「バックする際は
        後方の車両が通過するのを待ってから」と同じ手順を指示している。MPPI 側（core/mppi.py の
        `obs_ignore_behind_m`）は後方の相手を**無視する**ための判定で、後方情報を利用してはいない。

        宿主が `_rivals`（(x, y, ...) の並び）を持っているときだけ働く。
        持っていない／誰も居ないなら None ＝「後方は空き」＝従来どおり。
        ⚠️ 横は**車体座標**で測る（参照線基準は継ぎ目で壊れる・
        [[lateral_separation_meter_must_be_body_frame]]）。
        """
        rivals = getattr(self, "_rivals", None)
        if not rivals or pose is None:
            return None
        yaw = float(getattr(pose, "theta", 0.0))
        c, s_ = math.cos(yaw), math.sin(yaw)
        best = None
        for r in rivals:
            rx, ry = float(r[0]), float(r[1])
            dx, dy = rx - pose.x, ry - pose.y
            lon = c * dx + s_ * dy
            lat = -s_ * dx + c * dy
            if lon >= 0.0 or abs(lat) > self.REAR_LAT_M:
                continue
            d = math.hypot(lon, lat)
            if d <= self.ESCAPE_REAR_GUARD_M and (best is None or d < best):
                best = d
        return best

    def _rear_allowed_dist(self, pose) -> Optional[float]:
        """後方の相手を踏まえて許せる後退距離。None ＝ 制限なし（従来どおり）。"""
        if self.ESCAPE_REAR_GUARD_M <= 0.0:
            return None
        gap = self._rear_gap(pose)
        if gap is None:
            return None
        return max(0.0, gap - self.REAR_CONTACT_M)

    def _publish_gear(self, command: int) -> None:
        # セレクタを挟む構成では発行者をセレクタ1つに絞る。3つが出していると
        # DRIVE が REVERSE を上書きして後退できない（2026-08-02 実測）。
        # 【捨てずにセレクタへ渡す・2026-08-11 実測で修正】
        # 抑止したまま「何も出さない」ので、セレクタ構成では**脱出の後退ギアが
        # 車に一度も届いていなかった**（セレクタは DRIVE を無条件に出し続ける）。
        # 実測(run 20260811-194255, USE_MPPI=true): 平均 0.02m/s・v<0.5 97.9%・0周。
        # MPPI の稼働率は 0.0% だったので、壊していたのはセレクタ経路のこの穴。
        # 出口は1つのままにしつつ、こちらの意図はセレクタへ転送する。
        # 【中継は状態なので毎tick出し直す・2026-08-11 実測で追加】
        # この関数は遷移でしか呼ばれない（呼び出しは4箇所、いずれも脱出の開始/終了）。
        # ところが受け手の control_selector は `_mpc_gear_fresh()` = **0.3秒以内**を
        # 要求する level 判定なので、後退ギアは publish から 0.3秒で失効し、残りの
        # 約3.5秒の後退相はセレクタ既定の DRIVE に戻る。DRIVE + 正の速度指令は
        # AWSIM では **前進** なので（[[awsim_control_interface_facts]]）、脱出の
        # 後退相はそのまま障害物へ突っ込む動作になる。
        # 実測(run 20260811-205422, USE_MPPI=true, 発散修正後): スタック検知21回・
        # v<0.5 47.2%・最高 2.63m/s・0周。edge で出して level で読む非対称が原因。
        # 意図は状態なので毎tick流す（_control から _republish_gear_relay で呼ぶ）。
        self._gear_command = command
        if getattr(self, "_suppress_gear", False):
            self._republish_gear_relay()
            return
        gear = GearCommand()
        gear.stamp = self.get_clock().now().to_msg()
        gear.command = command
        self._gear_pub.publish(gear)

    def _republish_gear_relay(self) -> None:
        """セレクタ構成で、いま要求しているギアを毎tick中継へ流し直す。

        セレクタ側は鮮度(0.3s)で「まだその要求が生きているか」を判定するので、
        黙ると DRIVE に戻る。この関数が黙るのは mpc_controller が止まったときだけで、
        そのときは DRIVE へ戻るのがフェイルセーフとして正しい。
        """
        if not getattr(self, "_suppress_gear", False):
            return
        pub = getattr(self, "_gear_relay_pub", None)
        if pub is None:
            return
        relay = GearCommand()
        relay.stamp = self.get_clock().now().to_msg()
        relay.command = getattr(self, "_gear_command", GearCommand.DRIVE)
        pub.publish(relay)

    def _reverse_steer_from_map(self, commanded: float) -> float:
        """後方の空きから後退の舵を決める。既定（利得 0.0）では `commanded` をそのまま返す。

        【符号の導出】自転車モデル θ̇ = v·tanδ/L。後退は v<0 なので**左舵（δ>0）で
        θ が減る**。θ=0（+x を向く）で後退すると車体は -x へ下がり、θ が減ると
        進む向きは (-x, -y) ＝ **右後ろ**。
        ＝ **後ろ左が空いているなら舵は右（負）**。直感と逆。
        ⚠️ 向きの推定は過去に外している（`-sign(κ)` が実測の 58% で逆だった）。
           `test_escape_reverse_dir.py` が左右それぞれの期待符号を固定している。

        ⚠️ ROS に触らないこと（試験がスタブで実コードを叩けなくなる）。
        """
        if self.ESCAPE_REV_DIR_STEER <= 0.0 or self._free_space_m is None \
                or len(self._free_space_m) < 6:
            return commanded
        # ★M2: 型で絞る。空なら全型（従来）。型が分からない（分類器 OFF）なら絞らない。
        kinds = getattr(self, "WEDGE_REV_DIR_KINDS", "") or ""
        if kinds:
            k_now = getattr(self, "_wedge_kind_now", None)
            if k_now is not None and k_now not in {
                    z.strip() for z in kinds.split(",") if z.strip()}:
                self.rev_dir_skip_n = getattr(self, "rev_dir_skip_n", 0) + 1
                return commanded
        rear_l = float(self._free_space_m[3])   # 135deg ＝ 後ろ左
        rear_r = float(self._free_space_m[5])   # 225deg ＝ 後ろ右
        if abs(rear_l - rear_r) < self.ESCAPE_REV_DIR_MARGIN_M:
            return commanded                    # どちらでもない＝余計なことをしない
        steer = -self.ESCAPE_REV_DIR_STEER if rear_l > rear_r \
            else self.ESCAPE_REV_DIR_STEER
        self.rev_dir_n += 1
        self.rev_dir_log = (
            f"↩️向き 後ろ左={rear_l:.2f} 右={rear_r:.2f} → 舵{steer:+.3f}")
        # ★陽性対照（09-11 §111）: これまで rev_dir_log は属性に入るだけで**どこにも印字されず**、
        #   32 レースの判定が「発火 0 回」と誤読された（実際は mcap の舵で 97% 発火していた）。
        #   発火を必ず 1 行残す（ROS の logger は mixin 側に無い場合があるので getattr で守る）。
        _lg = getattr(self, "get_logger", None)
        if _lg is not None:
            try:
                _lg().warn(self.rev_dir_log + f"（{self.rev_dir_n} 回目）")
            except Exception:  # noqa: BLE001
                pass
        return steer

    def _publish_reverse_command(self) -> None:
        cmd = AckermannControlCommand()
        stamp = self.get_clock().now().to_msg()
        cmd.stamp = stamp
        cmd.lateral.stamp = stamp
        # Steer while backing up, towards the course centre line (bt_navigator picks the
        # sign; in reverse a left-hand steer swings the nose right). Backing up straight
        # leaves the heading unchanged, so resuming forward motion just drives into the
        # same wall or kart again -- observed as a repeating loop on the 3-car run.
        delta_max = self._escape_delta_max()
        steer = self._reverse_steer_from_map(self._reverse_steer)
        self._reverse_steer_used = steer
        cmd.lateral.steering_tire_angle = float(
            np.clip(self._reverse_steer_used, -delta_max, delta_max))
        cmd.lateral.steering_tire_rotation_rate = 0.0
        cmd.longitudinal.stamp = stamp
        # Positive magnitudes: the REVERSE gear supplies the direction.
        # Magnitudes only: the gear supplies the direction (measured against AWSIM,
        # a negative speed command simply does nothing in either gear).
        speed = self.ESCAPE_FWD_SPEED if self._escape_direction > 0 else self.REVERSE_SPEED
        cmd.longitudinal.speed = float(speed)
        cmd.longitudinal.acceleration = float(self.REVERSE_ACCEL)
        self._command_pub.publish(cmd)
        # 【脱出が出力を握っていることを明示する・2026-08-21 / 復活 23:59】
        # control_selector を挟む構成（従来の hybrid・USE_STUCK_RECOVERY）では、
        # セレクタは**中継ギアが REVERSE のときだけ**この出力を素通しする。
        # 脱出の**前進相はギアが DRIVE** なので、それだけだと追従器の出力に負ける。
        # ⚠️ 切り出し（21bb49a）でこの publish が落ち、**購読側だけが残っていた**
        #    ＝ 41a6513 の修正が無言で失効していた（ピアの静的検証で発覚）。
        # セレクタを使わないスタック（CONTROL_STACK=mpc / mppi）では publisher を
        # 持たない宿主もあるので、在るときだけ出す。
        pub = getattr(self, "_escape_owns_pub", None)
        if pub is not None:
            pub.publish(Bool(data=True))

    def _escape_stall_should_cut(self, v_abs: float, stalled_sec: float) -> bool:
        """脱出中に動けていない秒数が閾を超えたか（純関数・test_escape_stall_cut.py が固定）。"""
        return (self.ESCAPE_STALL_CUT_SEC > 0.0
                and v_abs < self.ESCAPE_STALL_V_MPS
                and stalled_sec >= self.ESCAPE_STALL_CUT_SEC)

    def _publish_zero_command(self) -> None:
        """アクセル 0・速度 0 の指令（舵は保つ）。ストール保護を避けるための「休み」。"""
        cmd = AckermannControlCommand()
        stamp = self.get_clock().now().to_msg()
        cmd.stamp = stamp
        cmd.lateral.stamp = stamp
        cmd.lateral.steering_tire_angle = float(getattr(self, "_reverse_steer_used", 0.0))
        cmd.lateral.steering_tire_rotation_rate = 0.0
        cmd.longitudinal.stamp = stamp
        cmd.longitudinal.speed = 0.0
        cmd.longitudinal.acceleration = 0.0
        self._command_pub.publish(cmd)
        pub = getattr(self, "_escape_owns_pub", None)
        if pub is not None:
            pub.publish(Bool(data=True))

    def _stall_watchdog(self, now_s: float, v_abs: float) -> bool:
        """脱出中の見張り。True＝この tick は「休み」の指令を出した（呼び元は publish しない）。

        休みが明けたら反対方向へ返す（同じ方向に押し直しても同じ壁）。
        """
        if self.ESCAPE_STALL_CUT_SEC <= 0.0:
            return False
        rest_until = getattr(self, "_stall_rest_until", None)
        if rest_until is not None:
            if now_s < rest_until:
                self._publish_zero_command()
                return True
            self._stall_rest_until = None
            self._stall_since = None
            self._escape_direction = -float(self._escape_active_direction)
            self.get_logger().warn(
                f"🛑休み明け。{'FWD' if self._escape_direction > 0 else 'REV'} へ返す")
            return False
        since = getattr(self, "_stall_since", None)
        if v_abs >= self.ESCAPE_STALL_V_MPS:
            self._stall_since = None
            return False
        if since is None:
            self._stall_since = now_s
            return False
        if self._escape_stall_should_cut(v_abs, now_s - since):
            self.escape_stall_cuts = getattr(self, "escape_stall_cuts", 0) + 1
            self._stall_rest_until = now_s + self.ESCAPE_STALL_REST_SEC
            self._stall_since = None
            self.get_logger().warn(
                f"🛑脱出が押し付け（|v|<{self.ESCAPE_STALL_V_MPS} が "
                f"{self.ESCAPE_STALL_CUT_SEC:.1f}s・{'FWD' if self._escape_active_direction > 0 else 'REV'}）"
                f"→ {self.ESCAPE_STALL_REST_SEC:.1f}s 指令 0 で休む（{self.escape_stall_cuts} 回目）")
            self._publish_zero_command()
            return True
        return False

    def _update_reverse_escape(self, now, pose) -> bool:
        """Back the car up on bt_navigator's request.

        Returns True when the reverse maneuver owns the control output for this cycle,
        in which case the caller must not publish the MPC's own command.
        """
        request_fresh = (
            self._reverse_request_time is not None and
            (now - self._reverse_request_time).nanoseconds / 1e9 < self.REVERSE_REQUEST_TIMEOUT)

        if self._reverse_active:
            # bt_navigator は後退フェーズと前進フェーズを同じトピックで交互に出すので、
            # 実行中に _escape_direction が反転しうる。開始時刻・開始座標を引き継いだままだと
            # 「後退の途中経過」を前進側の上限(8.0m/4.0s)で判定することになり、後退の距離上限が
            # 一切効かなくなる。実測: REVERSE_MAX_DISTANCE=3.0m のはずが 3.83m まで下がり、
            # 前進側の time limit(4.0s) で切れていた。向きが変わったら別の動作として測り直す。
            if self._escape_direction != self._escape_active_direction:
                # 区間ごとの実績を残す。後退にかかった時間を後から測るにはここしかない
                # （反転後は同じ動作のまま前進へ続くので、終了ログは前進側しか表さない）。
                seg_t = (now - self._reverse_started_at).nanoseconds / 1e9
                seg_d = float(np.hypot(pose.x - self._reverse_start_xy[0],
                                       pose.y - self._reverse_start_xy[1]))
                held = (seg_t < self.ESCAPE_MIN_PHASE_SEC and
                        seg_d < self.ESCAPE_MIN_PHASE_M)
            else:
                held = False

            if held:
                # まだ動ききっていないので反転を保留し、今のフェーズを続ける。
                # _escape_direction を戻すのが要点で、ギア・速度・上限の選択・終了ログの
                # すべてがこの1変数を見ているため、ここを直せば下流は自動的に揃う。
                self._escape_direction = self._escape_active_direction
                self.get_logger().warn(
                    f"Escape phase hold: まだ {seg_t:.1f}s / {seg_d:.2f}m しか動いていない"
                    f"（最低 {self.ESCAPE_MIN_PHASE_SEC}s または {self.ESCAPE_MIN_PHASE_M}m）",
                    throttle_duration_sec=1.0)
            elif self._escape_direction != self._escape_active_direction:
                # 【ラベルを独立に取る・2026-08-25】相の**終了時点の符号つき前進量**を出す。
                # ⚠️ 既存の `travelled` は符号なしなので、後ろへ転がってから前へ出た相を
                #    「動いた」と誤ラベルする。分離点の計算に使うラベルはこちらで取る。
                #    直前の後退相の移動量も並べる（「返して正解」の根拠になる場所か）。
                seg_fwd = (math.cos(self._reverse_start_yaw) * (pose.x - self._reverse_start_xy[0])
                           + math.sin(self._reverse_start_yaw) * (pose.y - self._reverse_start_xy[1]))
                if self._escape_active_direction > 0:
                    self.get_logger().warn(
                        f"📏影 前進相 終了: 符号つき前進量 {seg_fwd:+.2f}m "
                        f"（直前の後退相 {self._last_rev_travelled:.2f}m 舵 {self._reverse_steer:+.3f}）")
                else:
                    self._last_rev_travelled = seg_d
                    # 【戻りすぎの検出・2026-08-25 ピアの提案】後退 3.8m は直前の前進 +2.5m を
                    # **取り消して余る**距離で、車はエピソード開始位置より後ろへ戻る。そこから
                    # 前進すると**同じ楔へ同じ角度で入る**。開始位置からの距離を並べて確かめる。
                    back = 0.0
                    if self._episode_start_xy is not None:
                        back = float(np.hypot(pose.x - self._episode_start_xy[0],
                                              pose.y - self._episode_start_xy[1]))
                    self.get_logger().warn(
                        f"📏影 後退相 終了: 移動 {seg_d:.2f}m 起点から {back:.2f}m "
                        f"ヨー {float(getattr(pose, 'theta', 0.0)):+.2f} "
                        f"舵 {self._reverse_steer:+.3f} streak={self._escape_streak}")
                self.get_logger().warn(
                    f"Escape phase switched "
                    f"{'REV' if self._escape_active_direction < 0 else 'FWD'}"
                    f"->{'FWD' if self._escape_direction > 0 else 'REV'} "
                    f"(segment elapsed={seg_t:.1f}s, travelled={seg_d:.2f}m, "
                    f"peak={self._reverse_peak_speed:.2f}m/s)")
                self._escape_active_direction = self._escape_direction
                self._reverse_started_at = now
                self._reverse_start_xy = (pose.x, pose.y)
                self._reverse_start_yaw = float(getattr(pose, 'theta', 0.0))
                self._fwd_shadow_marks = set(); self._fwd_tz = None; self._fwd_tz_xy = None
                self._reverse_peak_speed = 0.0
                self._stall_since = None
                # 前進へ移ったら、実際に前へ出るまで待つ猶予の期限を置く（絶対時刻なので
                # 起点を送り続けても待ち時間は伸びない）。
                self._fwd_launch_until = (
                    now + rclpy.time.Duration(seconds=self.ESCAPE_FWD_LAUNCH_MAX_SEC)
                    if (self._escape_direction > 0
                        and self.ESCAPE_FWD_LAUNCH_MAX_SEC > 0.0) else None)

            # 【前進相の計測は前へ出てから】後退の勢いを殺している間は相が始まっていない
            # ものとして起点を送る。これをしないと相の 2.5秒のうち約1.0秒が減速に食われ、
            # 正味 0.08m で「進んでいない」と判定されて後退へ戻される（定数のコメント参照）。
            if (self._fwd_launch_until is not None
                    and self._escape_active_direction > 0
                    and self._odom is not None
                    and now < self._fwd_launch_until
                    and float(self._odom.twist.twist.linear.x) <= self.ESCAPE_FWD_LAUNCH_MPS):
                self._reverse_started_at = now
                self._reverse_start_xy = (pose.x, pose.y)
                self._reverse_start_yaw = float(getattr(pose, 'theta', 0.0))
                self._fwd_shadow_marks = set(); self._fwd_tz = None; self._fwd_tz_xy = None
                self.get_logger().warn(
                    "Escape forward launch: まだ前へ出ていないので前進相の計測を待つ "
                    f"(v={float(self._odom.twist.twist.linear.x):+.2f}m/s)",
                    throttle_duration_sec=1.0)

            elapsed = (now - self._reverse_started_at).nanoseconds / 1e9
            travelled = float(np.hypot(pose.x - self._reverse_start_xy[0],
                                       pose.y - self._reverse_start_xy[1]))
            # 掃引用。指令速度に対して実際に何m/s出たかを終了ログに残す。指令1.5に対して
            # 実測が頭打ちなら、それは指令追従ではなく AWSIM 側の後退速度上限を意味する。
            if self._odom is not None:
                self._reverse_peak_speed = max(
                    self._reverse_peak_speed,
                    abs(float(self._odom.twist.twist.linear.x)))
            # 【空振りの前進相を待たずに後退へ返す・2026-08-25】相は終わらせない
            # （終わらせると冷却が置かれ、次の後退要求が捨てられる＝run53 の2巡目）。
            fwd_prog = (math.cos(self._reverse_start_yaw) * (pose.x - self._reverse_start_xy[0])
                        + math.sin(self._reverse_start_yaw) * (pose.y - self._reverse_start_xy[1]))
            # 【影計測・2026-08-25】処置が OFF でも「ONなら発火したか」を数える。
            # ⚠️ ログの `travelled` は**相の終了時点の符号なし距離**で、判定式の入力
            #    （0.8秒時点の**符号つき前進量**）とは別物。後退→前進の切替直後は
            #    後ろへ転がるので、終了時 0.37m でも 0.8秒時点は負でありうる。
            #    ＝ 既存ログからは発火機会を数えられないので、ここで直接出す。
            #    指令は一切変えない（この if の中では何もしない）。
            if self._escape_active_direction > 0:
                # 符号が正へ転じた時刻 t_z（＝後ろへの転がりが終わった瞬間）を捕まえる。
                # ⚠️ 0.8秒などの**固定時刻**は転がりの長さ（約1.0秒・地点と速度で変わる）に
                #    依存するので、空振りでなく**方向転換の物理**を測ってしまう。実測で
                #    0.8秒版は正常相にも 86% 発火した。t_z はその依存を切り離す量。
                v_now = float(self._odom.twist.twist.linear.x) if self._odom else 0.0
                if self._fwd_tz is None and v_now > 0.05:
                    self._fwd_tz = now
                    self._fwd_tz_xy = (pose.x, pose.y)
                for mark in (0.8, 1.5, 2.0):
                    if elapsed >= mark and mark not in self._fwd_shadow_marks:
                        self._fwd_shadow_marks.add(mark)
                        self.get_logger().warn(
                            f"📏影 前進相 {mark:.1f}s: 前進量 {fwd_prog:+.2f}m")
                if (self._fwd_tz is not None and self._fwd_tz_xy is not None
                        and "tz" not in self._fwd_shadow_marks
                        and (now - self._fwd_tz).nanoseconds / 1e9 >= 0.7):
                    self._fwd_shadow_marks.add("tz")
                    tz_el = (self._fwd_tz - self._reverse_started_at).nanoseconds / 1e9
                    prog_tz = (math.cos(self._reverse_start_yaw)
                               * (pose.x - self._fwd_tz_xy[0])
                               + math.sin(self._reverse_start_yaw)
                               * (pose.y - self._fwd_tz_xy[1]))
                    self._fwd_shadow_n += 1
                    if prog_tz < 0.10:
                        self._fwd_shadow_stall += 1
                    self.get_logger().warn(
                        f"📏影 前進相 t_z={tz_el:.2f}s から0.7秒の前進量 {prog_tz:+.2f}m "
                        f"（累計 {self._fwd_shadow_stall}/{self._fwd_shadow_n}）")
            if self._fwd_stall_should_abort(
                    self._escape_active_direction, elapsed, fwd_prog):
                self._fwd_stall_aborts += 1
                self._fwd_stall_saved_sec += max(
                    0.0, self.ESCAPE_FWD_MAX_DURATION - elapsed)
                self._fwd_stall_rev_until = now + rclpy.time.Duration(
                    seconds=self.ESCAPE_FWD_STALL_REV_SEC)
                self._escape_direction = -1.0
                self._escape_active_direction = -1.0
                self._reverse_started_at = now
                self._reverse_start_xy = (pose.x, pose.y)
                self._reverse_start_yaw = float(getattr(pose, 'theta', 0.0))
                self._fwd_shadow_marks = set(); self._fwd_tz = None; self._fwd_tz_xy = None
                self._reverse_peak_speed = 0.0
                self._stall_since = None
                self._fwd_launch_until = None
                self._publish_gear(GearCommand.REVERSE)
                self.get_logger().warn(
                    f"🔁 前進が空振り（{elapsed:.1f}s で 前進 {fwd_prog:+.2f}m < "
                    f"{self.ESCAPE_FWD_STALL_M}m）。相は消費せずに後退へ返す")
                self._publish_reverse_command()
                return True

            reason = None
            if not request_fresh:
                reason = "request released"
            else:
                fwd = self._escape_direction > 0
                # 後退側だけ、連続失敗回数に応じて上限を伸ばす。前進側は従来どおり。
                grow = 1.0 + self.REVERSE_DIST_ESCALATE * float(self._escape_streak)
                rev_d = min(self.REVERSE_MAX_DISTANCE * grow, self.REVERSE_DIST_CAP)
                # ★後方の相手までで切り詰める（居なければ None＝従来と同じ値のまま）
                rear_d = self._rear_allowed_dist(pose)
                if rear_d is not None and rear_d < rev_d:
                    if not self._rear_clipped:
                        self._rear_clipped = True
                        self._rear_clip_count += 1
                        self.get_logger().warn(
                            f"🚸後方に車。後退を {rev_d:.2f}m → {rear_d:.2f}m へ切り詰める"
                            f"（累計 {self._rear_clip_count} 回）")
                    rev_d = rear_d
                # 距離で終わらせたいので、時間側もその距離を走り切れる長さにする
                # （AWSIM の後退は 1.39m/s 頭打ち。余裕を 0.6s 持たせる）。
                rev_t = max(self.REVERSE_MAX_DURATION, rev_d / 1.39 + 0.6)
                max_t = self.ESCAPE_FWD_MAX_DURATION if fwd else rev_t
                max_d = self.ESCAPE_FWD_MAX_DISTANCE if fwd else rev_d
                if elapsed > max_t:
                    reason = f"time limit ({max_t}s)"
                elif travelled > max_d:
                    reason = f"distance limit ({max_d}m)"

            if reason is not None:
                if self._escape_active_direction < 0:
                    self._last_rev_travelled = travelled
                self._reverse_active = False
                self._escape_last_end = now
                self._reverse_cooldown_until = now + rclpy.time.Duration(
                    seconds=self.REVERSE_COOLDOWN)
                # Hold DRIVE for a moment so the gear is definitely back before the MPC
                # starts commanding forward motion again.
                self._gear_restore_until = now + rclpy.time.Duration(seconds=0.5)
                self._publish_gear(GearCommand.DRIVE)
                self.get_logger().warn(
                    f"Reverse escape finished: {reason} "
                    f"(elapsed={elapsed:.1f}s, travelled={travelled:.2f}m, "
                    f"peak={self._reverse_peak_speed:.2f}m/s, "
                    f"cmd={self.ESCAPE_FWD_SPEED if self._escape_direction > 0 else self.REVERSE_SPEED:.2f}m/s)")
                # Start the resumed forward control from a standstill rather than from
                # whatever the MPC last commanded before the maneuver.
                self._escape_on_takeover(self._reverse_steer)
                # The MPC was bypassed for the whole maneuver, so its steer-rate limiter
                # still thinks the wheels are where they were before we started reversing.
                # They are actually at the angle bt_navigator just held, so hand that over
                # or the first forward command is clipped around a baseline that does not
                # exist and the steering has to slew back from the wrong side.

                return False

            if self.ESCAPE_STALL_CUT_SEC > 0.0:
                v_abs = abs(float(self._odom.twist.twist.linear.x)) if self._odom is not None else 0.0
                if self._stall_watchdog(now.nanoseconds * 1e-9, v_abs):
                    return True
            self._publish_gear(
                GearCommand.DRIVE if self._escape_direction > 0 else GearCommand.REVERSE)
            self._publish_reverse_command()
            return True

        # Not reversing: make sure we hand the gear back after a maneuver.
        if self._gear_restore_until is not None:
            if now < self._gear_restore_until:
                self._publish_gear(GearCommand.DRIVE)
            else:
                self._gear_restore_until = None

        if not request_fresh:
            return False

        in_cooldown = (self._reverse_cooldown_until is not None and
                       now < self._reverse_cooldown_until)
        # 【動けた後退の直後は冷却で捨てない・2026-08-25】冷却は「本当に閊えている車が
        # 後退を延々と繰り返す」ための歯止めだが、**直前の後退がちゃんと動けていた**なら
        # その心配は当たらない。run53 は 動けた後退(2.9m) → 空振りの前進 → 後退要求が
        # `still in cooldown; ignoring` で捨てられ、2巡目で 14秒になった。
        if (in_cooldown and self.ESCAPE_FWD_STALL_SEC > 0.0
                and self._last_rev_travelled >= self.ESCAPE_MIN_PHASE_M):
            self.get_logger().warn(
                f"冷却中だが直前の後退は {self._last_rev_travelled:.2f}m 動けていたので"
                f"要求を捨てない", throttle_duration_sec=2.0)
            in_cooldown = False
        if in_cooldown:
            self.get_logger().warn(
                "Reverse requested but still in cooldown; ignoring.",
                throttle_duration_sec=2.0)
            return False

        # 連続失敗の計数。前回の脱出から間が空いていれば数え直す。
        if (self._escape_last_end is not None and
                (now - self._escape_last_end).nanoseconds / 1e9 < self.REVERSE_STREAK_RESET_SEC):
            self._escape_streak += 1
        else:
            self._escape_streak = 0
        # ★後退で始まる脱出は、後方に車が居るなら**前進へ振り替える**（§41）。
        # 「止める」ではないのが肝: 凍結は楔の作り方そのもの
        # （[[escape_forward_gate_latches_with_heading_abort]]）。下がれる余地が
        # ESCAPE_REAR_MIN_M も無いときだけ向きを変え、あとは距離の切り詰めで足りる。
        if self._escape_direction < 0:
            rear_d = self._rear_allowed_dist(pose)
            if rear_d is not None and rear_d < self.ESCAPE_REAR_MIN_M:
                self._escape_direction = 1.0
                self._rear_flip_count += 1
                self.get_logger().warn(
                    f"🚸後方に車（下がれるのは {rear_d:.2f}m < "
                    f"{self.ESCAPE_REAR_MIN_M}m）。後退でなく前進で始める"
                    f"（累計 {self._rear_flip_count} 回）")
        self._rear_clipped = False
        self._reverse_active = True
        self._stall_rest_until = None
        self._escape_active_direction = self._escape_direction
        self._reverse_started_at = now
        self._reverse_start_xy = (pose.x, pose.y)
        self._reverse_start_yaw = float(getattr(pose, 'theta', 0.0))
        self._fwd_shadow_marks = set(); self._fwd_tz = None; self._fwd_tz_xy = None
        self._reverse_peak_speed = 0.0
        self._stall_since = None
        # 前進から始まる脱出も同じ扱いにする（相の切替と入口を揃える）。
        self._fwd_launch_until = (
            now + rclpy.time.Duration(seconds=self.ESCAPE_FWD_LAUNCH_MAX_SEC)
            if (self._escape_direction > 0 and self.ESCAPE_FWD_LAUNCH_MAX_SEC > 0.0)
            else None)
        self._episode_start_xy = (pose.x, pose.y)
        # ★楔の型をログに残す（2026-09-09・§102.16）。**挙動は変えない**＝計器だけ。
        # 型ごとの脱出時間を貯めて「どの型でいまの脱出が下手か」を測るための母数にする。
        # 実測（12 レース 37 回）: 壁型 65%・中央 21.4 秒／挟まれ 11%／不明 24%。
        _wk = ""
        # ⚠️ **毎エピソードで必ず捨てる**。前回の型が残っていると、分類に失敗した回に
        #    「前の型」で処置を切り替えてしまう（静かに間違う側の壊れ方）。
        self._wedge_kind_now = None
        if self.WEDGE_CLASSIFY > 0.0:
            try:
                k = self._wedge_kind(pose)
                self._wedge_kind_now = k        # ★M2 が読む（型ごとの処置の切り替え）
                if k is not None:
                    _, _cap, _cw, _nr, _bh = self._wedge_last
                    _wk = (f" 型={k} cap={'inf' if _cap is None or _cap == float('inf') else f'{_cap:.2f}'}"
                           f" 壁={'?' if _cw is None else f'{_cw:.2f}m'}"
                           f" 他車={_nr:.1f}m 後方={'なし' if _bh == float('inf') else f'{_bh:.1f}m'}")
            except Exception as e:      # noqa: BLE001
                _wk = f" 型=判定失敗({e})"
        self.get_logger().warn(
            f"Escape started (dir={'FWD' if self._escape_direction > 0 else 'REV'}, "
            f"streak={self._escape_streak}){_wk}")
        self._publish_gear(
            GearCommand.DRIVE if self._escape_direction > 0 else GearCommand.REVERSE)
        self._publish_reverse_command()
        return True


    def _publish_free_space(self, pose) -> None:
        """車体を中心に放射状のレイを飛ばし、塞がれるまでの距離[m]を配る。

        占有格子は 1=空き / 0=占有。ループで回すと 8本×160点の w2m 呼び出しが
        毎tick入って制御周期を削るため、全点を一括で添字に落として最初の occupied を
        探す（制御周期は壁ペナルティを作る隠れ変数なので、ここは削れない）。

        ⚠️ **他車が含まれるのは free_space_includes_rivals が true のときだけ**。
        既定では壁しか当たらない。理由と、受け手 bt_navigator 側の対になる設定に
        ついては _update_obstacles() の docstring を読むこと。
        """
        # 【宿主の _loop ではなく自前のカウンタで間引く・2026-08-21 の切り出しに伴う変更】
        # 呼ばれる周期は宿主の制御周期そのままなので、間引きの意味は変わらない。
        self._free_space_loop += 1
        if self._map is None or self._free_space_loop % self.FREE_SPACE_EVERY_N != 0:
            return
        data = self._map.data
        h, w = data.shape
        res = self._map.resolution
        ox, oy = self._map.origin[0], self._map.origin[1]
        steps = np.arange(self.FREE_SPACE_STEP_M,
                          self.FREE_SPACE_MAX_M + self.FREE_SPACE_STEP_M,
                          self.FREE_SPACE_STEP_M)
        ang = pose.theta + np.radians(np.array(self.FREE_SPACE_ANGLES_DEG))
        px = pose.x + np.cos(ang)[:, None] * steps[None, :]
        py = pose.y + np.sin(ang)[:, None] * steps[None, :]
        col = ((px - ox) / res + 0.5).astype(int)
        row = ((h - 1) - (py - oy) / res + 0.5).astype(int)
        inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        blocked = ~inside
        blocked[inside] |= (data[row[inside], col[inside]] == 0)
        # 各レイで最初に塞がれた添字。塞がれなければ最大距離。
        first = np.where(blocked.any(axis=1), blocked.argmax(axis=1), len(steps) - 1)
        msg = Float32MultiArray()
        msg.data = [float(steps[i]) for i in first]
        self._free_space_m = list(msg.data)      # ★後退方向の判断に使う
        self._free_space_pub.publish(msg)
