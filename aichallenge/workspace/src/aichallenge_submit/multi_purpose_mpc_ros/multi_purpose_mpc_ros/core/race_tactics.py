"""車間追従(ACC)と追い越しのステートマシン。MPPI に (speed_cap, lateral_offset) を返す。

なぜ bt_navigator から移すのか
------------------------------
bt_navigator は「参照経路を横にずらして MPC に追わせる」方式だった。実測すると
**指令の23%しか横に出ない**（オフセット実現率 +0.23）。原因は経路を追わせる形にある:
QP の実行可能性やコリドー中央目標との相殺で、経路をずらしても追従目標が動かない
場面がある。2026-08-01 に4通り（e_y の目標を線へ / 操舵レート上げ / コリドー拡幅 /
加速度上げ）を実測したが、いずれもこの比を 0.33 より上へ動かせなかった。

ここでは横シフトを「追わせる経路」ではなく **MPPI のコスト空間のバイアス**として渡す
（`w_cte * (cte - lateral_offset)^2`）。サンプルの選抜はコストの大小だけで決まるので、
指令が構造的に消える経路が無い。走路の外へ出る要求は境界・壁コストが同じ土俵で押し返す。

単独走行では (inf, 0.0) を返し、ソロ挙動を完全に維持する。

状態遷移
--------
    FREE ──lead を捕捉── FOLLOW ──条件が揃う── OVERTAKE ──抜き切る── FREE
                            ↑                      │
                            └──── 中断 ────────────┘
"""

import dataclasses
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class TacticsConfig:
    # --- lead 判定 ---
    # ⚠️ 大小関係 lookahead > stalk_dist > trigger_dist を必ず保つこと
    #    （lead を見つける前に仕掛ける / 寄せる前に仕掛ける、という不整合を防ぐ）。
    #    mppi_controller.py 側に起動時チェックあり。
    lookahead: float = 20.0        # [m] 前方この弧長内の他車を lead 候補にする
    lane_halfwidth: float = 1.6    # [m] 自車ラインから±これ以内 = 進路を塞いでいる
    # [s] lead 判定で他車の横移動をこの時間だけ外挿する。瞬間の横位置だけで見ると、
    # レースラインへ収束してくる途中の車を「塞いでいない」と判定し、両車が同じ線へ
    # 同時に収束して衝突コースになる。過大に見るのは「早めに減速」側なので安全。
    lead_predict_time: float = 1.5

    # --- 車間追従(ACC) ---
    time_gap: float = 0.45         # [s] 目標車間 = min_gap + time_gap * v
    min_gap: float = 3.0           # [m] 静止時の最小車間（カート2m + 余白）
    gap_kp: float = 0.8            # [1/s] 車間誤差 -> 許容速度の補正ゲイン

    # --- 追い越し ---
    # ❌【20m へ早める案は実装して否決・2026-08-13】14/18/20 → 20/24/28 を試した。
    # 動機は正しかった: BT が追い越しモードだった区間だけを測ると
    # （`overtake_segment_report.py`）区間中の速度は中央 base 2.68 / mppi 2.29 m/s で、
    # 上位チームの追走中 7.2-8.2 の3分の1。AWSIM の実加速は全開でも 0.36-0.58m/s²
    # （[[stopping_costs_15_seconds]]）なので 2→7m/s に 9-14秒かかり、区間長 4.8秒
    # では戻せない ＝ 減速し切ってから仕掛けたら手遅れ、という理屈。
    #
    # だが isolated（`mppi_overtake_iso.py --trigger-ab`、遠方接近シナリオを新設して
    # 測定）では **退行**した:
    #     旧 14/18/20  抜き 10/10  前進 174.3m  相手より遅い時間 7.6%
    #     新 20/24/28  抜き 10/10  前進 171.4m  相手より遅い時間 9.7%
    #     遠方4件のうち3件が悪化（遠方18m・左0.8 は前進 172→157m）
    # 理由の見当: `update()` は OVERTAKE に入ると `cap = inf` を返す（速度を落とさない）。
    # 仕掛けを 20m に早めると **20m 手前から ACC の車間管理が丸ごと外れ**、突っ込んで
    # から急減速する。実際 最低v が 5.23 → 3.54 に落ちた。
    # ＝ 早く仕掛けたいなら、先に「OVERTAKE 中も車間に応じた cap を残す」ほうを直すこと。
    #
    # ⚠️ isolated には壁もコリドーのクランプも無く両条件とも 10/10 で抜けるので、
    #    実機の「追い越しモード中にほぼ動かない 36-38%」は再現していない。
    #    狙った効果そのものは測れていない＝実ハーネスで再評価する余地は残る。
    trigger_dist: float = 14.0     # [m] この車間以内で始動を検討する
    commit_time: float = 0.6       # [s] これだけ追従してから仕掛ける（相手を見極める）
    pass_clearance: float = 1.7    # [m] ⚠️1.45 は A/B 不採用（主指標が逆に動いた・2026-08-25）
    offset_min: float = 1.0        # [m] これ未満は「別のライン」にならない
    max_offset: float = 2.5        # [m] 走路に収まる上限
    offset_rate: float = 2.5       # [m/s] 横シフトのランプ速度
    stalk_offset: float = 0.8      # [m] FOLLOW 中に抜ける側へ薄く寄せておく量
    # trigger_dist より大きく保つこと（仕掛けと同時に横へ出ると offset_rate の
    # ランプぶん出遅れる）。24 へ上げる案は trigger 20 とセットで否決（上記参照）。
    stalk_dist: float = 18.0       # [m] この車間以内で寄せ始める
    # 【抜く側のヒステリシス・2026-08-13】相手の横位置がこれ以内なら前回の側を保つ[m]。
    # 0 で従来動作（毎tick 符号だけで決め直す）。
    # 実測: 左右の幅差が 0.5m 未満の地点（サンプル70点中24点＝34%）では、
    # 相手の横位置が **2cm** ゼロをまたいだ瞬間に目標が +0.80 -> -0.80 と **1.6m 振れる**。
    # 幅差が大きい地点は `other > room + 0.5` の上書きが効くので発火しない。
    # OVERTAKE 中はラッチされるため、起きるのは FOLLOW の stalk 中だけ。
    # 別セッションが race131 で観測した「+0.83 -> -0.92」と一致する。
    # ⚠️【既定を 0（無効）に戻した・2026-08-13】理由は**効果を測っていないから**。
    # 測ったのは「反転が止まるか」（機構の確認）だけで、抜き/接触/罰秒への影響は
    # 未測定のまま既定をオンにしていた。規律「推測で振らない」に反する。
    # 採るなら isolated（壁・罰つき）で 抜き/接触/罰秒 を 2seed 以上で測ってから。
    #
    # ⚠️ 参考として bt_navigator 側の同型の欠陥（2枝にヒステリシスもデッドバンドも無い）
    #    について別セッションが測っている: 符号反転 6-11回/レース・振れ幅 中央
    #    1.23-2.44m は実在するが、8レース64件で反転後12秒以内の停滞 16% 対 基準 18%、
    #    Fisher p=0.742・オッズ比 0.86 ＝ 停滞を予測しない。
    #    **ただしこれは提出構成で動いている bt_navigator の話で、
    #      race_tactics（mppi_controller からのみ使用・提出構成では未起動）とは
    #      別のコードである。この数字を「MPPI 経路でも無効」の根拠に使ってはいけない。**
    # 側の入れ替えを相手の居る側へは行わせない（近接時のみ）。False で従来動作。
    # 詳細は update() の該当箇所。
    # 並走中とみなす縦距離[m]。0 で無効（既定）。詳細は update() の該当箇所。
    overlap_hold_m: float = 0.0
    # 【能動版の被覆率だけを影で測る・2026-08-24】True でも**指令は一切変えない**。
    # 並走中に「相手を空ける側へ目標を書く」能動版が、BASE と**違う指令になる秒**
    # （＝有効秒）を数えるためだけの計測。詳細は update() の該当箇所。
    overlap_probe: bool = False
    # 【並走中は相手を空ける側へ**目標を書く**（能動版）・2026-08-24】
    # 並走とみなす縦距離[m]。0.0 で無効（既定＝挙動不変）。詳細は update() の該当箇所。
    overlap_active_m: float = 3.0
    side_swap_respects_rival: bool = False
    # 【寄せる側は「相手の体」で決める・2026-08-24】この距離[m]以内に居る相手だけを
    # 「その側を塞いでいる」とみなす。0.0 で無効（既定＝挙動不変）。詳細は update()。
    lane_pick_m: float = 10.0
    # 【A: 追い越し中の縦の保護・2026-08-24】横が寄り切っていないのに縦を詰めるのを止める。
    # ⚠️ 既存の `ramped_min_gap_m` は `overtake_acc_until_clear`(恒久 False・env 無し)の
    #    **中に閉じ込められていて一度も実行されていない**。ここは**外側**に置く。
    # 実測（クラウド run49・発進）: OVERTAKE 中は `cap=inf` で ACC が丸ごと外れ、
    #    e_y=-0.76（d3 を外すのに要る -1.66 に未達）のまま 4.45m→2.43m を 4.1m/s で詰め、
    #    車体間 **0.36m** で接触 → **10.5秒 1.39m/s** に張り付き → 40秒地点 **71.8m**
    #    （正常な回は 155-183m）。曝露は **13.0秒/戦・7エピソード**。
    # ⚠️ 2026-08-13 に否決された「ACC を残す」案の退行原因は**相手より遅くなって下がる**こと
    #    だった。ここでは `max(cap, 相手速度)` を**必ず内側に持つ**ので、車間は縮まないが開きもしない。
    # 0.0 で無効（既定＝挙動不変）。
    pass_min_gap_m: float = 0.0
    # 【B: 側の判定に走路幅を使う・2026-08-24】既定 False ＝ 従来（相手が居るかだけ見る）。
    # ⚠️ `_side_taken` は「その側に相手が居るか」しか見ておらず、**相手の向こうに残る幅**を
    #    見ない。そのため相手の外に 3m 空いていても「塞がれている」と判定し、
    #    両側そう判定されると `side=0`（寄せない）に落ちる。実測（決定論ハーネス 045440/045905）:
    #    左は -0.51m で確かに通れないが、**右は -0.21〜+0.19m できわどく、方法で符号が変わる**。
    #    ＝ 相手の体を引いた残り幅で判定しないと、通れる側を捨てる。
    # ⚠️ 幅は **相手の居る地点**で見ること。自車の足元で見ると符号が変わる
    #    （同じ曝露で 左 +0.38m 対 -0.51m）。通るのは相手の横なので相手の所が正しい。
    lane_room_aware: bool = True
    # 【相手を走路境界にする・2026-08-25】0.0 で無効（既定・挙動不変）。
    # OVERTAKE 中、選んだ側で相手の所の残り幅 slack>=0 なら、相手の弧長区間に
    # 半平面 (左: cte >= lat_r + rival_bound_m / 右: cte <= lat_r - rival_bound_m) を課し、
    # 横に出切ったら（|ego_lat - lat_r| >= rival_bound_m）その相手の楕円を外す。
    # 値は物理の最小 1.30（半幅の和）+ 横追従誤差 p90 0.12 ≒ 1.45 を想定。
    rival_bound_m: float = 0.0
    rival_bound_span_s: float = 2.6    # [s] 相手の弧長区間を先読みで伸ばす秒数（MPPI の地平と同じ）
    lane_min_clearance: float = 1.30   # [m] 物理的に通れる最小＝両車の半幅の和
    # ⚠️【2026-08-25】これは**理論値**で、実車の接触は中心間 **≈1.85m** で起きる（0.55m 小さい）。
    #    影計測用の比較値。0.0 で無効（＝計測しない）。指令には一切使わない。
    clearance_shadow_m: float = 0.0
    # 影計測用の比較 pass_clearance。0.0 で無効。指令には一切使わない。
    # ⚠️ `pass_clearance: 1.7` は中心間で、**実測の接触 ≈1.85 より小さい**。
    pass_clear_shadow_m: float = 0.0
    # 影計測: OVERTAKE 中に「横が足りない かつ TTC がこの秒数未満」の秒を数える。0.0 で無効。
    # 指令には一切使わない。否決版（距離で切る）との違いを測るためのもの。
    pass_ttc_shadow_sec: float = 0.0
    # 【★処置】OVERTAKE 中、横が足りず TTC がこの秒数未満なら相手速度に合わせる。0.0 で無効。
    pass_ttc_sec: float = 0.0
    lane_span_pts: int = 2             # 相手の前後この点数ぶんの最狭点で見る（点間隔≒1m）
    # ❌【OVERTAKE 中も寄り切るまで ACC を残す案は実装して否決・2026-08-13】
    # 早い仕掛け(20m)が退行した原因を「ACC が外れて突っ込む」と読んで入れたが、
    # 2x2（仕掛け距離 × この旗）で測ると**両方の主効果が負で交互作用も無い**:
    #     旧14m・ACC無し 174.3m/7.6%   旧14m・ACC維持 171.8m/7.7%
    #     新20m・ACC無し 171.4m/9.7%   新20m・ACC維持 169.0m/9.9%
    # ＝ ACC を残しても早い仕掛けは救えない。仮説は否定された。
    # そもそも効きようがなかった: `required_offset()` は「間隔がちょうど
    # pass_clearance になる横シフト量」を返すので、**「指令を出し切った」と
    # 「間隔が pass_clearance に達した」は設計上ほぼ同じ条件**。しかも横シフトの
    # ランプは offset_rate=2.5m/s で 0.9m を 0.36秒で終える。実測でも
    # OVERTAKE 451tick 中 cap が効いたのは **18tick(4%)** だけだった。
    # True にすれば動くが、複雑さに見合う効果は無い。
    finish_margin: float = 3.0     # [m] 相手がこれだけ後方に下がったら完了
    # 横に寄り切ったが `pass_clearance` に届いていないときに守る縦の車間[m]。
    # 0.0 で無効（既定・従来どおり cap=inf）。詳細は update() の該当箇所。
    # 追い越し中に相手より遅い速度を指令しない（車間は開かないが縮みもしない）。
    # False で従来どおり。詳細は update() の該当箇所。
    side_room_clearance: float = 0.85  # [m] シフト先の外側に要る走路余裕（半幅0.725+余白）
    side_room_m: float = 15.0      # [m] 幅を確認する先読み距離（固定長・従来）
    # 【相対速度で決まるマニューバ長・2026-08-25】0.0 で無効（＝固定長のまま）。
    pass_rel_disp_m: float = 6.0   # 追い越しに要る相対変位（車長+余白）
    pass_len_min_m: float = 8.0
    pass_len_max_m: float = 15.0   # ⚠️ 上限を切らないと同速の相手で 40m に張り付く
    pass_rel_min_mps: float = 1.0  # ⚠️ 発進の同時加速で L が爆発するのを防ぐ下限
    pass_len_shadow: bool = False  # 影計測: 固定長と相対速度長で判定が食い違う秒を数える
    # 【統合ゲートの影計測】要求幅[m]。0.0 で無効。2.50 = 接触1.85 + 自車半幅0.65。
    gate_shadow_need: float = 0.0
    # 【★処置】マニューバ長のあいだ保つべき **`_side_room` の値**[m]。0.0 で無効。
    # ⚠️ **単位に注意**: `_side_room` は `ub − side_room_clearance(0.85)` ＝「線から出せる量」で、
    #    走路の生の幅ではない。したがって 2.50 は **生の幅 3.35m** を要求していることになる。
    #    設計時の意図（生の幅で 2.50 = 接触1.85 + 自車半幅0.65）より **0.85m 厳しい**。
    #    ⚠️ ただし A/B（grid_20260826-034128）も影計測も**この厳しい版**で測っており、
    #       代償の線 8/8 通過・帯内着手 29→15 はこの版の実測値。**測ったものを出す**。
    #    ⚠️ 緩い版（room >= 1.85 − |相手lat| 相当）は**未測定**。次に測る候補。
    # 【★2026-08-26 既定 ON（2.50）】ABBA 4対4 の結果:
    #   代償の線 **8/8 通過**: 40秒地点 167.8→190.0m ／ ラップ1で d3 の前に出る s 50.9-59.8（≤65・8/8）
    #                          主1 59.1→62.1 ／ 膠着秒 32.3→24.5（いずれも悪化なし）
    #   主指標   帯の中で着手した本 **29→15（73%→47%）** ✅ ／ 1.39ピン(壁型) 17.3→8.0 ✅
    #            1.39ピン(接触型) 16.9→16.0 ＝ **不変** ❌（＝「接触罰を減らす」とは書かない）
    # ⚠️ 戻し条件: クラウドで **40秒地点が悪化** または **ラップ1で d3 の前に出る s > 65** が
    #    **2本続いたら戻す**（`MPPI_PASS_GATE=0.0`）。
    pass_gate_need: float = 2.50
    # 【★側ラッチ・2026-08-26】ゲートが側を入れ替えたあと、その側を保持する秒数。0.0 で無効。
    # 実測（f48a022 の楔ハーネス2本）: 側入替 30回/17回 のうち増分は **1レースに2つの
    #   solve 窓に集中**（最大 22回が 6.7秒以内 ＝ 3.3回/秒）。mcap の実軌跡で見た
    #   「実際に左右をまたいだ回数」は同じ窓で **0回 と 3回** ＝ **指令だけが往復して
    #   車が追従しきっていない**（振れ幅は |lat| ≤ 0.82m で蛇行にはなっていない）。
    # ⚠️ 入替直後（±2秒）の接触は **0件**なので、これは「実害を消す」変更ではなく
    #    「実害が出る前に狭める」変更。前科 side_swap_overrides_onto_rival は
    #    側の上書きで中心間 1.30m の真横接触を出している。
    # 陽性対照: `側入替` が **バースト数（1本あたり数回）まで落ちる**。落ちなければ効いていない。
    # ⚠️【T2: 既定 0.0 ＝ ラッチ無し】側ラッチは f48a022 の入替の往復を止めるが、
    #    事前登録した④（真横の中心間<1.85m の秒）が **7.4/14.4 → 14.0/24.0 と不合格**のまま。
    #    ④は入替回数と無相関で指標として失敗しているが、**登録した線は登録した線**なので
    #    「挙動を変えない版」を用意する。実軌跡の再生では 3.0→0.0 で変わるのは
    #    run77 の着手だけ（7→8: s=214 が増え・s=128→121）。run74/79 は同一。
    gate_latch_sec: float = 0.0
    # 【★継続ゲート・2026-08-26】着手ゲートを OVERTAKE 中も毎 tick 評価し、
    # 抜ける側の幅が要求を割ったら追い越しを畳んで FOLLOW へ落とす。既定 OFF（挙動不変）。
    #
    # 【なぜ要るか】run77（20:10版・321.5秒）の失点 41秒のうち **29秒が1件**:
    #   着手は s≈206（そこでは右 4.3-4.6m で判断は正しい）。相手 d2 は 9-13m 先で
    #   6.2-7.9m/s ＝ **我々と同速で抜けない**。それでも OVERTAKE は off=+1.01 を
    #   **136m 保持したまま** s=333-342 に入る。そこは地図で右が崩れる帯:
    #       s=330 右 4.18 → s=333 右 3.00 → s=336 右 2.60 → s=343 右 2.34
    #   許容 2.34-0.85=1.49 に対し目標 +1.01・回頭中で角が壁 → 7.2→0.0m/s → 29秒。
    #   run74 の s72-93 の楔も同型（s=66 で右 4.42 → s=70 で 2.88 → s=74 で 1.88）。
    # ＝ **ゲートは着手の瞬間しか守っていない**。OVERTAKE の中断条件は
    #   `abort_speed×abort_time` と `abort_head_err` だけで、**着手後に側の幅を
    #   再評価しない・時間や距離の上限も無い**（BT の「⏱️15秒で打ち切り」は影）。
    #
    # 【地図での被覆・2026-08-26】要求 3.35m（= 2.50 + side_room_clearance 0.85）:
    #   左が満たす 54.6% ／ 右が満たす 49.2% ／ **どちらも満たさない 5.8%**
    #   両側不足の帯（3m以上）は **157-162 / 165-170 / 333-340 の3本だけ**。
    #   ＝ 撤回した曲率版（|κ|>0.132 で全周の 21%）と違い、狭い帯にしか効かない。
    #
    # ⚠️ **並走中は落とさない**（`overlap_active_m` の外でだけ落とす）。abort は
    #    `_target_offset = 0.0` を書くので、相手がまだ 2-4m 前に居るときにやると
    #    **線の上に居る相手へ横から寄る**指令になる（[[side_swap_overrides_onto_rival]]
    #    run49・384.7m と同型）。真横は既存の「並走回避」（overlap_active_m 3.0・既定ON）が
    #    `keep = copysign(offset)` で寄せを保つので、そちらに任せる。
    #    run77 は lead 9-12m・run74 も同様なので、この保護を足しても狙いは取り逃さない。
    # ⚠️ 側の入替は OVERTAKE 中には起きない（ゲートの枝は FOLLOW 側にあり、
    #    OVERTAKE の枝は手前で return する）。ここは「落とすか続けるか」の二択。
    pass_gate_hold: bool = False
    pass_gate_hold_hyst: float = 0.3   # [m] 落とす閾は need − これ
    # 【★畳んだ直後の再着手を禁じる・2026-08-27】0.0 で無効。
    # 初版は「落ちた後は通常ゲートで再着手」だったが、**それだと機能しない**。
    # ピアの再生（run74/77/79 の実軌跡＋相手再生・本物の RaceTactics）:
    #   継続落ち **15/11/5 回**、落ちた s は 57-59/71/89/185/205/231/255/275/287/310/332 と全周に散り、
    #   **着手が 13→22 / 7→16 / 9→10 に増えた** ＝ 落とす → 窓が 1m 進む → ゲートが通る →
    #   また着手、のループ。楔ハーネスで観測した 総秒 +39/+58秒 の正体はこれ。
    # ＝ 畳んだ直後に同じ相手へ再着手できる限り、継続ゲートは**振動を足すだけ**。
    # ⚠️ 私は当初この発火率を「オフライン代理の artifact」と読んだが**誤り**で、実態だった。
    gate_hold_cooldown_sec: float = 3.0
    # 【★畳むのは「抜けない相手」のときだけ・2026-08-27 ピアの案】0.0 で無効（幅だけで畳む＝従来）。
    # `v_ego − v_rival < これ` が `_GATE_HOLD_REL_SEC` 続いているときだけ畳む。
    #
    # なぜ要るか（ピアの実軌跡再生・cooldown 3.0 でも残る問題）:
    #   継続落ちは 11/7/5 回で **s=57-59・71・89・185・231・275・310 ＝ 通れない帯の全部**で起きる。
    #   1回 ≈10秒の待ちなら **+70-110秒/本** で、楔ハーネスの +39/+58秒 と桁が合う。
    #   ＝ **幅だけを条件にすると全周の 36% で畳む**（L=15 で 2.50 を保てるのは 35.3%）。
    # 狙いの3件は全部「**抜けない相手**＋狭い帯」:
    #   run77 s=171→342 は d2 と同速（6.2-7.9 対 8.0）／run79 s=50→70 も d2 と同速。
    #   一方「抜ける相手が狭い帯を通過するだけ」は畳む必要が無い（すぐ前に出られる）。
    # ⚠️ `pass_length` の `rel = max(v − v_rival, pass_rel_min_mps)` は下限で潰すので、
    #    ここでは**生の差**を見る（潰した後だと同速の相手を判別できない）。
    # 既定 1.0（= `pass_rel_min_mps` と同じ意味の「抜ける速度差」）。0.0 で無効＝幅だけで畳む。
    gate_hold_rel_mps: float = 1.0
    # 【★連続秒とヒステリシス・2026-08-27】ピアの再生で **run77 の本命を取り逃した**ため。
    #   既定（1.0秒・ヒステリシス無し）の再生: 継続落ち 6/3/2＝11（予測どおり）・
    #   着手 14/8/9（base 13/7/9 ＝ 再着手の膨らみ無し）だが、狙いは **2/3**:
    #     run74 t=16 s=73 ✅ ／ run79 t=62 s=57 ✅ ／ **run77 t=146 s=310 ❌**
    #   run77 は rel が 0.0 前後で揺れ、「1.0秒 連続」が壁の 4.5秒前までに成立しなかった。
    # ＝ 二値の連続判定は**境界で揺れる量に弱い**。入りと切りの閾を分けて、
    #    一度「抜けない」と見たら +hyst を超えるまでその判定を保つ。
    gate_hold_rel_sec: float = 1.0   # [s] 「抜けない」が続くべき秒
    gate_hold_rel_hyst: float = 0.3  # [m/s] 切りの閾は gate_hold_rel_mps + これ
    # 【★2026-08-27 実測で発覚: 「いま速いか」ではなく「速く走れるか」で見る】
    # 楔ハーネス（相手 1.2-2.3m/s ＝ **確実に抜ける相手**）で `継続落ち 2回/5回`。
    # 予測は 0回だった。🛑行の rel は **+0.9 / -0.7 / -0.1 / -1.5 / +0.2 / -0.4 / -1.6**:
    #   ＝ 相手が速いのではなく、**自車が相手に合わせて減速していた**（lead 3.2-8.7m の真後ろ）。
    # `v_ego − v_rival` は「詰まって同速になっている」状態でも 0 になるので、
    # **抜くべき場面（遅い車の後ろで待たされている）を「抜けない相手」と誤判定する**。
    # 実測の代償: 総秒 353.3/406.1 → **501.6/454.9**（落ち 2回で +148秒）。
    #   s=117 の落ちは `lead=3.8m/1.5m/s` ＝ 1.5m/s の車の後ろで追い越しを畳んで ACC に戻った。
    # ＝ 見るべきは **出せる速度**（`v_corner_limit`）と相手の速度の差。着手ゲートが
    #   `gain = v_corner_limit − rival_speed` で見ているのと同じ量にそろえる。
    # True で `v_corner_limit − rival_speed`／False で `v − rival_speed`。
    # ⚠️【2026-08-27 既定を False へ戻した】`v_corner_limit − rival_speed` はハーネスの
    #    誤判定は消すが**本命も消す**。ピアの再生: 狙い 3/3 → **1/3**。
    #    run77（s=310-316 は直線寄りで v_limit≈9.7・d2 7.1 → gain 2.6）と
    #    run79（s=57・d2 7.0）を「抜ける」と判定して畳まない。しかし実際はどちらも
    #    **170m / 30m 抜けずに壁**。「出せる速度なら抜けるはず」でも、
    #    **同速の相手には現に追いつけていない**、が事実。
    gate_hold_rel_use_limit: bool = False
    # 【★相手の速度で切る・2026-08-27 ピアの案】0.0 で無効。
    # 2つの誤判定は**相手の速度で綺麗に分かれる**:
    #   楔ハーネスの落ち（誤判定）: v_lead **1.2-2.3m/s**（遅い車の後ろで自車が減速しただけ）
    #   実軌跡の落ち（本物）      : v_lead **6.5-7.4m/s**（速い相手に追いつけていない）
    # ＝ 「速い相手に追いつけていない」ときだけ畳む。遅い相手（ゴースト・d3・止まった車）の
    #    後ろでは畳まない＝ ACC で待たされる誤判定（総秒 +148秒）が消える。
    gate_hold_rival_min: float = 4.0   # [m/s] 相手がこれ未満なら畳まない
    # 【★近傍の幅不足は相手の速度に関係なく畳む・2026-08-27 ピアの案】0.0 で無効。
    # bench の壁の帯分布（48ペア・base→ON）: s=60-80 **31→18**（畳みの直後＝機構が効いた）
    #   だが s=300-320 が **11→22** ＝ 壁は減ったのでなく**再配分**されていた。
    # s=300-320 の型（run80 seed3 ほか17本）:
    #   🎯着手 s=287 room_gate=2.60(L15) → **s=306.7 で右の壁**（lat −2.07・v 8.5）
    #   幅は s=299.7 で 3.50 → **301.8 で 2.55 → 303.8 で 2.10**。
    #   着手窓 287-302 の最小は 2.55（room 2.60 で通る）で、**崩れは窓の 1.8m 外**。
    #   ＝ run74 s=69（幅 2.40 に落ちるのが窓の 1m 外）と**同じ「窓の端」問題**。
    # しかも rel は **+1.1（抜ける相手）** なので rel/rival_min の条件では対象外。
    # ＝ 「もう目の前が狭い」ときだけは、相手が速かろうが畳む。
    # ⚠️ `_side_room` は窓の最狭点なので、短い窓の値は必ず長い窓以上。よって
    #    「近傍が不足」なら「遠い窓も不足」が自動的に成り立つ（判定は独立でない）。
    gate_hold_near_m: float = 0.0      # [m] 近傍の先読み距離（提案値 6.0）
    # 【★着手の地図禁止帯・2026-08-27】"290-345" のように書く。カンマで複数可。
    # 空文字で無効（既定＝挙動不変）。a>b なら折り返しをまたぐ帯として扱う（例 "340-10"）。
    #
    # なぜ帯なのか: **窓では塞げないから**。着手時点の判断は正しく（room_gate 2.60-3.20）、
    # 害は 20-170m 後に出る。窓 L を伸ばす案は m 単位で不安定（run74 s=69 は崩れが窓の 1m 外、
    # s=287 は 1.8m 外）で、bench の L=15/20/25 掃引でも壁は減るが接触と秒が増えて不採用だった。
    #
    # [290,345] の根拠（クラウド直近6本のうち2本・29-34秒 ＝ **予選で一番大きい単独の失点源**）:
    #   run77 🎯 s=171 side=+1 → 171m 保持 → s=342 で壁（29秒）
    #   run85 🎯 s=298 side=+1 v=8.6 lead=10.9m/6.2m/s room_gate=2.75(L15) → s=333-343 で壁（34秒）
    #   bench s=298 → 306/340 でも同型。
    # 地図（生の幅）: s=300 左4.52/右3.42 → **325 左2.14 → 330 左2.00** → 333 左2.62/右3.00
    #   → 336 左2.88/右2.60 → 343 左4.06/右2.34。＝ s=298 で左に着手すると 30m 後に 2.00 に入る。
    # ⚠️ s=55-80 は入れない（ラップ1の d3 パスが s=50-61 で完了するので殺してしまう）。
    # ⚠️ **run77 の s=171 着手はこれでは防げない**（帯外）。帯は「帯の中で始める追い越し」だけを止める。
    # ⚠️ 帯の直前（s=285-289）で着手すれば素通りする。窓の端問題を帯の端問題に置き換えただけ、
    #    という批判は正しい。ただし帯の端は**地図で固定**なので、L のように相手速度で動かない。
    commit_ban_s: str = ""
    # 【★遅い相手は禁止帯の例外・2026-08-27 ピアの要求】相手がこれ未満なら帯でも着手を許す。
    # 理由: run75 の唯一の脱出口（**止まった d3 の後ろ**・🎯 s=302/306/314）が帯の中にある。
    #   例外が無いと、止まった車の後ろで永久に待つ **57.4秒** を再演する
    #   （[[gate_refusal_never_flips_side]]）。帯は「速い相手を狭い帯で抜きに行くな」であって
    #   「止まった車の後ろで詰んでいろ」ではない。
    # ⚠️ `gate_hold_rival_min` と**同じ既定値だが別のつまみ**にしてある。共用すると、
    #    継続ゲートの調整が禁止帯を黙って変える（今夜2つ見つけた「配線の事故」と同じ型）。
    #    意味が同じうちは同じ値に揃えること。
    commit_ban_rival_min: float = 4.0
    # 【★畳み帯・2026-08-27】"325-345" 形式（`commit_ban_s` と同じパーサ）。空で無効。
    # OVERTAKE 中に自車 s が帯へ入ったら **rel/rival_min に関係なく畳む**。
    # ⚠️ `pass_gate_hold` とは**独立**に効く（幅で畳む版は出さないと決めたため）。
    #
    # なぜ帯なのか（他の版が全部落ちた記録）:
    #   幅だけ → 全周 36% で畳む／rel<1.0 → 楔ハーネスで誤発火（+148秒）／
    #   出せる速度 → 本命を取り逃す（3/3→1/3）／rival_min → ヘアピンの1件を捨てる／
    #   近傍 6m → 8回/本・完走 27→22／**着手禁止帯 → 壁 5→5（着手は 100m 手前だった）**
    # ＝ 残るのは「**その帯に入るときに畳む**」だけ。
    # 区間 bench の実測: 壁の直前の着手は s=207/207/230/230（ヘアピン帯）＋1件だけ 297。
    #   ＝ 100m 前に着手したオフセットを保持したまま s=302-322 に入る run77 型で、
    #     着手側の禁止帯では止まらない。
    # ⚠️ 帯は全周の 6% 程度に限ること。広げるほど「畳むだけで何も取り返さない」空振りが増える。
    # ⚠️ 止まった相手は例外（`commit_ban_rival_min` を共用）。run75 の脱出口を塞がないため。
    hold_ban_s: str = ""
    # 【★同速の相手には着手しない・2026-08-27 利用者の指示】0.0 で無効（既定＝挙動不変）。
    # `v_ego − rival_speed`（**生の速度差**）が `commit_rel_sec` の間 これ以上 続かないと着手しない。
    #
    # 根拠（今日の結論・`docs/spec/surrogate-bench.md` 7章）:
    #   到達式 `s0 + (gap + 車体長)·v/rel` は run77/85/86/87 の **4例すべて**で楔・壁の位置を当てた。
    #   同速の相手（rel 1.4-2.4）だと到達距離が **60-91m** になり、その間 2.50m を保てる場所は
    #   **コースに 0.0%**。＝ **始めた時点で終われないことが確定している追い越し**を始めている。
    #   7版の「いつ畳むか」は全部落ちた（畳んでも既に手遅れ・畳む代償のほうが大きい）。
    #   ＝ 残るのは「**そもそも始めない**」だけ。
    # ⚠️ `ot_gain_min`（コーナー限界 − 相手速度 ≥ 1.2）とは別物。あちらは「抜いて稼げるか」で
    #    **出せる速度**を見る。ここは「**現に追いつけているか**」で自車の実速度を見る。
    #    run77 は gain 2.6 で通るが rel 1.4 ＝ 現に追いつけていない、が今日の実測。
    # ⚠️ 遅い相手（d3・止まった車）は rel が大きいので自然に通る。ラップ1の d3 パスは殺さない。
    # 【★2026-08-27 更新: 「同速」ではなく「走行中の相手に少しだけ速い」が失敗帯】
    # 実ログ9本の 🎯 70件に、bag で「20秒内に相手が自車の 3m 後ろへ」を当てた実測:
    #     相手速度 [0,2)   n=15  抜けた **100%**  rel中央 +5.3   ← d3・止まった車
    #              [2,4)   n=13       **92%**          +5.0
    #              [5.5,6) n=12        67%            +2.7   ← 走行中の d2
    #              [6,6.5) n=12        50%            +2.0
    #              [6.5,7) n= 6        50%            +1.7
    #     rel 帯 [1.5,2.5) は **12件中 3件（25%）しか抜けず**、失点直結の
    #     run77 s=171(rel 2.2)・run85 s=298(1.8-2.4)・run87 s=224(1.5) が**全部ここ**。
    # ＝ 見送るべきは「**相手が走行中（≥5.5）で、かつ少ししか速くない（rel<2.5）**」。
    # ⚠️ `rel < 閾` **だけ**で切ってはいけない。遅い相手の後ろで**自車が失速している**ときも
    #    rel は小さくなる（楔ハーネスで実測: lead 1.5m/s の後ろで畳んで総秒 +148秒）。
    #    `commit_rival_min_mps` が無いと、**抜くべき場面（遅い車の後ろ）を止めてしまう**。
    commit_rel_min_mps: float = 0.0   # [m/s] 0.0 でこの機構ごと無効（既定＝挙動不変）
    commit_rival_min_mps: float = 0.0  # [m/s] 相手がこれ未満なら見送らない（0.0 ＝ 相手で絞らない）
    commit_rel_sec: float = 1.0    # [s] rel が閾以上で続くべき秒（1 tick の雑音で着手しない）
    commit_rel_hyst: float = 0.3   # [m/s] 一度「足りている」と見たら 閾−これ まで保つ
    # 【★影モード・2026-08-27】判定だけ回して**指令は一切変えない**。既定 OFF。
    # なぜ要るか: この処置は一晩で設計を **5回** 作り直しており（幅だけ → 冷却 → rel →
    #   出せる速度 → 相手の速度）、そのたびに前の版が実測で不合格になった。
    #   現時点の根拠は**実軌跡の再生だけ**で、利得はクラウドでしか測れない。
    #   一方 `pass_gate_hold=False` だと判定自体を回さないので、**OFF で出すと何も学べない**。
    # ＝ 影で出せば、次のクラウド本から「**畳むはずだった場所と直後の速度**」が読め、
    #   ON の採否を推測でなく実測で決められる（run75 の教訓と一貫）。
    # ⚠️ 影の回数は **上界**。実際に ON にすると畳んだ後は FOLLOW になり、着手し直すまで
    #   評価されないので減る。ここでは冷却だけ真似て、着手のやり直しは真似ない。
    # ⚠️ 既定 **True**（＝出荷する）。クラウドは env を通さないので、既定でないと
    #    次の本で何も学べない。指令は変えないので出荷しても挙動は一字一句同じ
    #    （試験 test_shadow_never_blocks_a_commit が陽性対照つきで固定）。
    pass_gate_hold_shadow: bool = True
    # 影計測: 緩い版（room >= contact_sep_m − |相手lat|）なら通ったかを数える。指令は変えない。
    gate_loose_shadow: bool = False
    contact_sep_m: float = 1.85    # 実測の接触距離（中心間）
    # 【★停止車の後ろの目標車間】0.0 で無効。楕円の縦 2.6m + オーバーシュート分。
    # 🚨【2026-08-26 20:10 戻した】afbffe4 の初クラウド走行 **run75 が 484.8秒**（直前の c8dd813 は 307-337）。
    #   ログ: スタック検知 **8回** ／ `停止車間` **14.1秒**（ローカル 2.2-5.8）／ `床外し` **15.1秒**（run72/73 は 2.7）
    #        OVERTAKE で lead 1.9-4.1m/1.6-2.8m/s が t=114-147・253-267 に連続＝**這う相手の後ろに長時間**
    #   afbffe4 で変えたのはこれだけなので、**これを疑うのが筋**。
    # ⚠️ 事前登録の戻し条件は「2本続いたら」だったが、**1本で戻す**。理由:
    #    ①崩れ幅が 150秒超と大きい ②予選終盤で1本の損失が重い ③戻す先（c8dd813）は
    #    run72/73 で 307-337秒の実績がある。**規律より安全側を取る、という明示的な逸脱。**
    # 【★2026-08-26 既定 4.0】ABBA 4対4（grid_20260826-074326・全 30Hz 6周）:
    #   主   **楕円の中に居た秒 1.9 → 0.2（-89%・4/4ペアで改善）** ／ 脱出 2.5 → 1.8回
    #   代償 **全部通過**: 発進25m **83.3 → 99.1m（+16m）** ／ d3 パス s 変化なし（51.9-58.8）
    #        膠着秒 **11.5 → 2.3（4/4ペアで減少）** ／ 主1 59.6 → 66.1 ／ 🎯着手 16.75 → 14.25
    #   対照 `停止車間` 5.8/4.4/3.7/2.2秒（ON のみ・BASE 0）
    # ＝ 「4m で待つだけになる」危険は現れず、むしろ膠着も発進も良化した。
    # ⚠️ 戻し条件: クラウドで **膠着(前)秒** or **主1** or **40秒地点** が悪化 が **2本続いたら**
    #    `MPPI_STOPPED_GAP=0.0`。
    stopped_min_gap_m: float = 0.0
    stopped_rival_mps: float = 0.5   # これ未満を「停止車」とみなす
    # [m] 直線条件で見る先読み距離。幅チェックと同じ窓を使い回してはいけない。
    # 点間隔は約1mで、25m先までの最大曲率を取ると「このコースのどこにいても
    # 25m以内にコーナーがある」ため条件が常に不成立になった（実測 0.22〜0.29 に対し
    # 上限 0.13）。寄り切りに要るのは十数mなので、そのぶんだけ見る。
    kappa_window_m: float = 12.0

    # --- 直線条件（速度差と詰まり時間で連続的に開放する） ---
    # 固定の kappa_max は「自車が全開で走る前提」の値で、このコースでは全周の2割しか
    # 通らない。相手が遅ければ急な区間でも抜けるので、稼げる速度差に応じて開放する。
    # ⚠️【既定は据え置き・A/B用に env 化・2026-08-23】
    # 複数チーム10走行の実測（ピア分析）:
    #     秒/周 と **v<4m/s の秒/周** の相関 r=**+0.911**（R²=0.83）
    #     秒/周 と **壁接触** の相関        r=**-0.293**（**無関係・符号すら逆**）
    #   決定的な反証: shibuya は壁接触18件・罰0秒で **52.4秒/周（全体2位）**。
    # ＝ **壁に擦っても遅くならなければ速い。** 我々の負けは v<4 が +5.2秒/周（6周で31秒）。
    # そして見送り理由の **43%が「曲率」**（最大）で、その **83%は既に 0.13 まで
    # 開いた状態で落ちて**いる。真の κ で測っても 12m窓の最大が 0.13以下なのは 39% だけ。
    # ＝ **式ではなく定数が律速**。
    # ⚠️ 上げるリスクは壁ではなく**相手との接触**（罰は r=+0.76 で効く）。
    #    A/B では追突署名を必ず副指標に入れること。
    # ⚠️【2026-08-24 訂正】「見送り理由の43%が曲率＝定数が律速」はもう成り立たない。
    #    (a) あれは K28 前(0.13/0.20)の測定 (b) `reasons` は**排他でない**（1tick で複数 append）
    #    実測: K28(0.20/0.28)稼働の8走行で **見送り理由に曲率は1件も出ない**（標本約700）。
    #    クラウド4本の応答曲線でも kappa_ahead は 中央0.130/p90 0.189/**最大 0.232 < hard 0.28**、
    #    通過率は 0.20/0.28 で既に **100%**、0.24 以上へ上げても**変化なし**。
    #    さらに母数の **70% が stale**（FOLLOW 5秒で hard 全開放）＝ kappa_max はほぼ効かない。
    #    ＝ **K28 が最後の一手。曲率ゲートに余裕はゼロなので、これ以上開ける A/B は走らせない。**
    kappa_max: float = 0.20        # [1/m] 通常時の上限（R16.7m）
    kappa_hard_max: float = 0.28   # [1/m] 全開放時の上限（R7.7m）。これ超では仕掛けない
    ot_gain_min: float = 1.2       # [m/s] 稼げる速度差がこれ未満なら仕掛けない
    ot_gain_full: float = 4.0      # [m/s] この速度差で上限を hard まで全開放
    stale_time: float = 5.0        # [s] FOLLOW がこれだけ続いたら詰まりとみなし全開放

    # --- 自車の健全性ガード ---
    # 【相手速度基準に相対化する】ACC は相手速度まで自車を落とすので、絶対速度で
    # 始動を禁じると「相手が遅いほど追い越せない」逆転になる。ガードの本意は
    # 「壁で停止/スピン中に仕掛けない」なので、絶対下限だけ残す。
    min_speed_floor: float = 1.2   # [m/s] 真に止まっているときは仕掛けない
    # 【前が這っているなら自車の低速は「前のせい」・2026-08-24 クラウド run58 で確認】
    # `min_speed_floor` は自車の**実速度**を見るので、前が這っているときに
    # **自己強化のデッドロック**を作る:
    #     前が 0.8m/s → ACC が cap=1.3 → 自車 0.68 → v<1.2 で「停止中」→ 着手拒否
    #     → 抜かないので前が退かない → 自車は速くならない → 永久に拒否
    # 実測（run58 t=100・s=244-250）: `FOLLOW lead=4.0m/0.8m/s cap=1.3 見送り[停止中]`
    # が **15.5秒**（失点14.7m）。同型の停滞は run56/58 で再現。
    # ⚠️ 床の本意は「壁で停止/スピン中に仕掛けない」（上のコメント）。**前が居て、その前が
    #    這っている**なら、その解釈は当たらない。むしろ横へ出るのが唯一の解であり、
    #    待っても状況は変わらない（[[parked_rival_is_the_top_loss]]: 相手が0なら
    #    「相手速度を下限にする」系の機構は全部0になる）。
    # lead の速度がこの値[m/s]以下なら、自車の低速では着手を止めない。0.0 で無効。
    stalled_lead_floor_skip: float = 1.2
    max_head_err: float = 0.6      # [rad] 方位が乱れているときは仕掛けない
    abort_speed: float = 1.0       # [m/s] 追い越し中にこれ未満へ失速したら…
    abort_time: float = 1.5        # [s]   …これだけ続いたら中断
    abort_head_err: float = 1.0    # [rad] 方位がこれ超なら即中断


# 【側ラッチの猶予・2026-08-26】lead が `lookahead`(20m) の縁で出入りするだけで
# ラッチが解けてしまう問題の対策。`_enter(FREE)` は 1 tick でも lead を失えば呼ばれるので、
# 「エピソード終了」の判定としては脆すぎた。
# 実測（20260826-215108）: `gate_latch_sec=3.0` なら構造的に起きないはずの
#   **1つの solve 窓(6.7秒)に入替 4回** が出ていた。停止・低速の相手の後ろは
#   まさに lead が縁で明滅する状況で、そのたびにラッチが解けて入れ替わっていた。
# ＝ 「lead が居ない」が **この秒数続いたとき**を初めてエピソード終了とみなす。
# つまみにしない（内部のチャタリング除去で、外から回す量ではない。外側の上限は
# `gate_latch_sec` が持っている）。
_GATE_LATCH_GRACE_SEC = 1.0

# ⚠️【2026-08-27 つまみに出した】当初この 1.0秒 を定数にしていたが、ピアの再生で
#    **run77 の本命（壁の 4.5秒前）を取り逃す**原因になった。振れないと直せないので
#    `gate_hold_rel_sec` へ移した。ここは互換のための別名。
_GATE_HOLD_REL_SEC = 1.0


def pass_length(v_ego: float, v_rival: float, cfg: TacticsConfig) -> float:
    """追い越しを終えるまでに自車が進む距離[m]。**相対速度で決まる**。

    追い越しに要る相対変位を `pass_rel_disp_m`（車長+余白）とすると
        所要時間 T = rel_disp / (v_ego - v_rival)
        そのあいだに自車が進む距離 L = v_ego * T
    ＝ **相手が遅いほど短く、同速に近いほど発散する**。
        d3 相手 (5 対 2m/s) → T=2.0s **L=10m**   ／ d2 相手 (7 対 6) → T=6.0s **L=42m**
    ⚠️ 固定 15m は、低速車相手には**2倍近い過大**で、同速の相手には**過小**。
       地図の実測: 2.50m を保てる区間は L=8m なら全周の **91%**、L=15m なら **64%**、L=25m なら **33%**。
       ＝ 固定長は「d3 は通れるのに拒否し、d2 は通れないのに許可する」向きに誤る。
    """
    # ⚠️ 相対速度の**下限**が要る。発進は自車も相手も加速中で v−v_rival が一瞬 0 に近づき、
    #    下限が無いと L が爆発して**発進の着手が消える**（TTC 版が -73m を払ったのと同じ罠）。
    rel = max(v_ego - v_rival, cfg.pass_rel_min_mps)
    return min(max(cfg.pass_rel_disp_m * v_ego / rel, cfg.pass_len_min_m), cfg.pass_len_max_m)


def required_offset(lat: float, side: float, cfg: TacticsConfig) -> float:
    """抜くために自車が線から出るべき横シフト量[m]（正の大きさ）。

    要るのは自車と相手の**間隔**が `pass_clearance` 以上になること。自車は側
    `side` の `need` [m] に立ち、相手は線から `lat`（左が正）に居るので:

        相手が反対側 (lat*side < 0) … 間隔 = need + |lat| → need = clearance - |lat|
        相手が同じ側 (lat*side > 0) … 間隔 = need - |lat| → need = clearance + |lat|

    【2026-08-12 二分岐が逆だったのを修正】旧実装は**反対側**のときに |lat| を
    足していた。`side` は必ず相手の逆に取る（`side = 1 if lat <= 0 else -1`）ので
    これは通常ケースのほぼ全部に効く経路で、相手が線から 0.8m ずれているだけで
    need = 2.5m に膨らみ、走路の余裕 2.15m を超えて `幅不足2.15/2.50` となり
    **追い越しが恒久的に始動できなかった**（isolated 試験で 20秒間ずっと FOLLOW、
    相手と同じ 4.5m/s で追走したまま）。実際に要るのは 0.9m で、そのとき間隔は
    0.8 + 0.9 = 1.7m と足りている。相手がレースライン上ぴったりに居ることは
    まず無いので、常時効く。

    ⚠️ [[pass_needs_more_separation_than_we_can_make]] と同じ「要求＞作れる量」の
       構造に見えるが、あちらは作れる側が足りない話。ここは**要求側が誤って
       膨らんでいた**ので、ゲートを下げずに要求を正すのが筋。
    """
    if lat * side < 0.0:
        need = cfg.pass_clearance - abs(lat)
    else:
        need = cfg.pass_clearance + abs(lat)
    return min(max(need, cfg.offset_min), cfg.max_offset)


def pass_gap_cap(gap, rival_speed, cfg):
    """横が寄り切っていない間に守る縦の速度上限[m/s]。

    `gap` を `pass_min_gap_m` まで詰めてよいが、そこから先は相手に合わせる。
    ⚠️ **戻り値は必ず `rival_speed` 以上**。ここが下限を持たないと「相手より遅い指令」
       になり、**下がってから横へ出る**往復になる（2026-08-13 に isolated で否決された
       挙動そのもの。旧14m・ACC無し 174.3m 対 ACC維持 171.8m）。追突を防ぐには
       **詰めない**ことで足り、**下がる**必要はない。
    """
    want = rival_speed + cfg.gap_kp * (gap - cfg.pass_min_gap_m)
    return max(want, rival_speed)


class RaceTactics:
    FREE, FOLLOW, OVERTAKE = "FREE", "FOLLOW", "OVERTAKE"

    def __init__(self, cfg: TacticsConfig):
        self.cfg = cfg
        self.state = self.FREE
        self.offset = 0.0          # 実際に出している横シフト（ランプ後）
        self._target_offset = 0.0
        self._since = 0.0          # 現在の状態に居る時間 [s]
        self._slow_since = 0.0
        self.lead_gap = float("inf")
        self.lead_lat = 0.0
        self.lead_speed = 0.0
        self._last_side = 0.0      # 直前に選んだ抜く側（ヒステリシス用）
        self._blockers = []        # 進路を塞いでいる相手すべて (ds, lat, speed)
        self.lane_pick_sec = 0.0   # lane_pick が側を変えた/寄せを止めた総秒（被覆率）
        self.floor_skip_sec = 0.0  # 「前が這っているので床を外した」総秒（陽性対照）
        self.bound_sec = 0.0       # 相手を境界化した総秒（陽性対照）
        self.bound_skip_sec = 0.0  # うち横に出切って楕円を外した秒（膠着解消の本体）
        self.bound_gate_sec = 0.0  # 幅不足を slack>=0 で通した秒（着手側の躊躇の解消）
        self.lane = None           # MPPI に渡す半平面。None なら従来どおり
        self.floor_skip_narrow_sec = 0.0  # そのうち「幅不足」も立っていた秒（取り分の上限を測る）
        self.narrow_passable_sec = 0.0    # 幅不足で拒否したが**物理的には通れた**秒（★主指標）
        self.narrow_blocked_sec = 0.0     # 幅不足で拒否し、実際に通れなかった秒（正しい拒否）
        self.clear_diff_sec = 0.0         # 影計測: 1.30 と 1.85 で側の判定が食い違った秒
        self.pass_clear_diff_sec = 0.0    # 影計測: pass_clearance を上げると着手判定が変わる秒
        self.ttc_diff_sec = 0.0           # 影計測: TTC 版の縦の保護が発火する秒
        self.ttc_start_sec = 0.0          # 同・発進窓(40秒)以内の分（否決の代償が消えたかの検査）
        self.ttc_hold_sec = 0.0           # ★処置が実際に cap を掛けた秒（陽性対照）
        self.pass_len_relax_sec = 0.0     # 影計測: 固定は拒否・相対長は許可（取り分）
        self.pass_len_tighten_sec = 0.0   # 影計測: 固定は許可・相対長は拒否（代償）
        self.pass_len_sum = 0.0           # 影計測: 相対長の時間平均を出すため
        self.pass_len_sec = 0.0
        self.gate_block_sec = 0.0         # 影計測: 現行は通すが統合ゲートは拒否する秒
        self.gate_block_start_sec = 0.0   # 同・発進窓(40秒)の分（★第一の検査）
        self.gate_open_sec = 0.0          # 影計測: 現行は拒否だが統合ゲートは通す秒
        self._gate_log = ""
        self.commit_log = ""          # 🎯着手の1行（遷移の瞬間だけ更新）
        self.gate_block_log = ""      # 🚫拒否の1行（per-tick・ON 腕でも出す）
        self.gate_strict_only_sec = 0.0  # 影計測: 厳しい版だけが拒否した秒
        self.gate_strict_only_log = ""
        self.stopped_gap_sec = 0.0    # ★停止車の後ろで目標車間を広げた秒（陽性対照）
        self.gate_flip_n = 0          # ★ゲートが拒否した側から反対側へ入れ替えた回数
        self.gate_stopped_bypass_sec = 0.0  # ★止まった相手の後ろで両側拒否→ゲートを外した秒
        self._gate_latch_side = 0.0   # ★ゲートが入れ替えた側（保持中は 0 以外）
        self._gate_latch_t = 0.0      # 保持を始めてからの経過秒
        self._gate_latch_idle = 0.0   # lead を失っている連続秒（猶予の判定用）
        self.gate_latch_sec_total = 0.0  # ★ラッチが side を上書きした秒（陽性対照）
        self.gate_hold_n = 0          # ★継続ゲートが追い越しを畳んだ回数（陽性対照）
        self.gate_hold_sec = 0.0      # ★同・秒（落ちた tick を積む）
        self.gate_hold_log = ""       # 🛑継続落ちの1行（per-tick・落ちた s を帯に帰属させる）
        self._hold_block_t = 0.0      # 畳んだ後に再着手を禁じる残り秒
        self._hold_block_idle = 0.0   # そのあいだ lead を失っている連続秒
        self._hold_slow_t = 0.0       # 相対速度が足りていない連続秒（畳む条件）
        self.gate_hold_block_sec = 0.0  # ★再着手を禁じた秒（陽性対照）
        self.gate_hold_shadow_n = 0   # ★影モードで「畳むはずだった」回数（指令は変えない）
        # ⚠️ 影は **指令の経路が読む変数を一切触ってはいけない**。冷却を実の
        #    `_hold_block_t` と共用していたら、着手の見送り理由に `継続落ち直後` が入り
        #    **影なのに着手を止めていた**（試験は OVERTAKE を出ないので検出できなかった）。
        #    影専用のタイマを分ける。
        self._hold_shadow_block_t = 0.0
        self._ban_bands = self._parse_bands(cfg.commit_ban_s)
        self._hold_ban_bands = self._parse_bands(cfg.hold_ban_s)
        self.gate_hold_band_n = 0     # ★畳み帯で畳んだ回数（陽性対照）
        self._commit_rel_t = 0.0      # rel が足りている連続秒
        self.commit_rel_block_sec = 0.0  # ★速度差不足で着手を見送った秒（陽性対照）
        self.commit_ban_sec = 0.0     # ★禁止帯で着手を見送った秒（陽性対照）
        self.commit_ban_skip_sec = 0.0  # ★帯内だが遅い相手なので許した秒（run75 の脱出口）
        self.commit_n = 0              # 着手回数（陽性対照）
        # 【並走保持の被覆率を測るための計数・2026-08-23】
        # ⚠️ `[mppi] solve` は200tickに1行しか出ないので、**診断文字列の grep 件数は
        #    標本間隔に支配されて使えない**（run44 で「停止中」1件＝実時間10.1秒）。
        #    処置が**何回・何秒**触ったかは、A/B の希釈率そのものなので tick で数える。
        self.overlap_hold_sec = 0.0    # 並走保持に居た総秒
        self.overlap_hold_n = 0        # そのエピソード数
        # ⚠️【有効秒・2026-08-24】保持は `_target_offset` を**書き換えない**だけなので、
        #    目標が既に 0.0 なら「0を保つ」＝ BASE と**まったく同じ指令**＝無処置。
        #    実測（A/B 16本の診断17標本）**10/17 が off=+0.00/+0.00**。
        #    発火秒ではなく**この有効秒**が A/B の被覆率の分母になる。
        self.overlap_hold_eff_sec = 0.0
        # --- 能動版の影計測（指令は変えない）---
        self.probe_sec = 0.0        # 並走かつ lead 無し＝処置が効きうる秒
        self.probe_eff_sec = 0.0    # そのうち**能動版の目標が BASE(0.0) と違う**秒＝有効秒
        self.probe_room_sec = 0.0   # 有効秒のうち、必要量を走路の余裕が飲める秒
        self.probe_shift = 0.0      # ∫|能動版の目標 − いま出している offset| dt
        self.probe_lead_sec = 0.0   # 参考: 並走だが lead が居る（＝別の枝）秒
        # --- 能動版（実際に指令を変える）---
        self.active_sec = 0.0       # 能動版が指令を書いた秒
        self.active_room_sec = 0.0  # そのうち必要量を走路の余裕が飲めた秒
        self.active_flips = 0       # 側が反転した回数（振れの監視）
        self._active_side = 0.0
        self._clock = 0.0              # update の積算時刻（エピソードの切れ目の判定用）
        self._overlap_last = -9e9

    # ------------------------------------------------------------------
    @staticmethod
    def _parse_bands(spec: str):
        """"290-345,10-20" → [(290.0, 345.0), (10.0, 20.0)]。空なら []。

        ⚠️ 壊れた指定で**黙って無効化しない**こと（死んだつまみの作り方そのもの）。
        読めない要素は捨てるが、読めたものは必ず返す。
        """
        out = []
        for part in (spec or "").split(","):
            part = part.strip()
            if not part or "-" not in part.lstrip("-"):
                continue
            a, _, b = part.partition("-")
            try:
                out.append((float(a), float(b)))
            except ValueError:
                continue
        return out

    def _in_ban(self, ego_s: float, bands=None) -> bool:
        """帯の中か。a>b は折り返しをまたぐ帯（例 340-10）。"""
        for a, b in (self._ban_bands if bands is None else bands):
            if a <= b:
                if a <= ego_s <= b:
                    return True
            elif ego_s >= a or ego_s <= b:
                return True
        return False

    @staticmethod
    def _project(ref, x, y):
        """点を参照経路の (弧長, 横位置) に落とす。横は左が正。"""
        wp = int(ref.grid.query(np.array([x]), np.array([y]))[0])
        dx, dy = x - ref.x[wp], y - ref.y[wp]
        lat = math.cos(ref.psi[wp]) * dy - math.sin(ref.psi[wp]) * dx
        return wp, ref.s[wp], lat

    def _find_lead(self, ref, ego_s, ego_lat, rivals, total_s):
        """進路を塞いでいる前走車を選ぶ。横移動を外挿してから判定する。"""
        cfg = self.cfg
        best = None
        self._blockers = []
        self._blocker_idx = []
        for ri, (rx, ry, rvx, rvy) in enumerate(rivals):
            wp, s, lat = self._project(ref, rx, ry)
            ds = s - ego_s
            if ds < -total_s / 2.0:
                ds += total_s
            elif ds > total_s / 2.0:
                ds -= total_s
            if ds <= 0.0 or ds > cfg.lookahead:
                continue
            # 横速度を参照方位へ分解して外挿する
            c, sn = math.cos(ref.psi[wp]), math.sin(ref.psi[wp])
            lat_rate = -sn * rvx + c * rvy
            lat_pred = lat + lat_rate * cfg.lead_predict_time
            if min(abs(lat), abs(lat_pred)) > cfg.lane_halfwidth + abs(ego_lat):
                continue
            speed = math.hypot(rvx, rvy)
            # ★ lead 以外も残す。側の決定には**全部**が要る（下の `_side_taken`）。
            self._blockers.append((ds, lat, speed, wp))
            self._blocker_idx.append(ri)
            if best is None or ds < best[0]:
                best = (ds, lat, speed)
        return best

    def _side_slack(self, ref, side, dist_m, clearance=None):
        """その側へ出たとき、相手の体を避けてなお残る幅[m]。負なら通れない。

        `_side_room` は走路境界(ref.ub/lb)しか見ず相手の占有を引かない。ここは
        **相手が居る地点の走路幅**から相手の体ぶんを引く。塞ぐ相手が居なければ None。
        ⚠️ 評価地点は**相手の所**。自車の足元で見ると符号が変わる（実測 +0.38 対 -0.51）。
        """
        worst = None
        for ds, lat, _sp, wp in self._blockers:
            # ⚠️ **側で相手を絞ってはいけない**。左へ出るときも、右寄りに居る相手から
            #    `lane_min_clearance` は要る。線上(lat=0)の相手を側で絞ると
            #    「どちらの側も塞いでいない」という穴になる（`_side_taken` の既存の穴）。
            #    ここは塞ぐ相手**全部**に対して残り幅を取る（解析側 `wasright.py` と同じ式）。
            if not (0.0 < ds <= dist_m):
                continue
            slack = self._slack_at(ref, wp, lat, side, clearance)
            worst = slack if worst is None else min(worst, slack)
        return worst

    def _slack_at(self, ref, wp, lat, side, clearance=None):
        """**相手が居る地点**で、その側へ出たとき相手の体を避けてなお残る幅[m]。

        負なら通れない。区間（前後 `lane_span_pts` 点）の**最狭点**で取る。
        ⚠️ 自車の足元で測ってはいけない（同じ曝露で +0.38 対 -0.51 と符号が変わる）。
        """
        cfg = self.cfg
        # clearance を差し替えられるようにする（影計測用。既定は cfg の値＝挙動不変）
        cl = cfg.lane_min_clearance if clearance is None else clearance
        n = len(ref.ub)
        k = int(cfg.lane_span_pts)
        idx = [(int(wp) + j) % n for j in range(-k, k + 1)]
        if side > 0:
            return ((float(np.min(ref.ub[idx])) - cfg.side_room_clearance)
                    - (lat + cl))
        return ((lat - cl)
                - (float(np.max(ref.lb[idx])) + cfg.side_room_clearance))

    def _side_blocked(self, ref, side, dist_m):
        """その側が使えないか。room 版なら幅で、従来版なら相手の有無で判定する。"""
        if self.cfg.lane_room_aware:
            sl = self._side_slack(ref, side, dist_m)
            return sl is not None and sl < 0.0
        return self._side_taken(side, dist_m)

    def _side_taken(self, side, dist_m):
        """その側へ寄ると相手の体に当たるか。`_side_room` が見ていない占有を見る。"""
        if side == 0.0:
            return False
        for ds, lat, _sp, _wp in self._blockers:
            if 0.0 < ds <= dist_m and side * lat > 0.0 \
                    and abs(lat) < self.cfg.pass_clearance:
                return True
        return False

    def _overlapped(self, ref, ego_s, ego_lat, rivals, total_s, span=None):
        """並走中の相手が居るか。`_find_lead` と**同じ投影**で |ds| だけを見る。

        ⚠️ `_find_lead` は `ds <= 0.0` で相手を除外するので、**並走(ds≈0)と
           前に出た直後(ds<0)が見えない**。追い越しで最も危険な相が、戦術層から
           消えている。
        """
        cfg = self.cfg
        for rx, ry, _rvx, _rvy in rivals:
            wp, s_, lat = self._project(ref, rx, ry)
            ds = s_ - ego_s
            if ds < -total_s / 2.0:
                ds += total_s
            elif ds > total_s / 2.0:
                ds -= total_s
            if abs(ds) > (cfg.overlap_hold_m if span is None else span):
                continue
            if abs(lat) > cfg.lane_halfwidth + abs(ego_lat):
                continue
            return True
        return False

    def _overlap_probe(self, ref, ego_wp, ego_s, ego_lat, rivals, total_s, span=3.0):
        """能動版なら**何を指令するか**を計算して返す。指令には一切使わない。

        返り値 (want, need, room, lat, wp):
            want … 能動版の目標オフセット[m]（走路の余裕でクランプ済み）
            need … `required_offset` が要求する大きさ[m]
            room … その側に出せる量[m]（`_side_room`＝走路境界のみ）
            lat  … 相手の横位置[m]（左が正）／ wp … 相手の居る waypoint 番号
        並走している相手が居なければ None。
        ⚠️ lat/wp は `keep` 枝（＝相手の側へ寄ったまま保つ）の占有判定に要る。
           `_side_room` は相手を引かないので、これ無しでは相手の上に目標を書ける。

        側は `_pick_side` と同じ「相手の逆」。⚠️ `_side_room` は**相手の占有を引かない**
        （[[side_swap_overrides_onto_rival]]）ので、ここでも幾何の余裕でしかない。
        """
        cfg = self.cfg
        best = None
        for rx, ry, _rvx, _rvy in rivals:
            wp, s_, lat = self._project(ref, rx, ry)
            ds = s_ - ego_s
            if ds < -total_s / 2.0:
                ds += total_s
            elif ds > total_s / 2.0:
                ds -= total_s
            if abs(ds) > span:
                continue
            if abs(lat) > cfg.lane_halfwidth + abs(ego_lat):
                continue
            if best is None or abs(ds) < abs(best[0]):
                best = (ds, lat, wp)
        if best is None:
            return None
        lat, wp_r = best[1], best[2]
        side = 1.0 if lat <= 0.0 else -1.0
        need = required_offset(lat, side, cfg)
        room = self._side_room(ref, ego_wp, side)
        return side * min(need, room), need, room, lat, wp_r

    @staticmethod
    def _window(ref, wp, dist_m):
        """wp から前方 dist_m ぶんの waypoint 番号。点間隔は経路によって違うので実測する。"""
        n = len(ref.x)
        spacing = max(1e-3, float(ref.s[1] - ref.s[0]))
        k = max(2, int(dist_m / spacing))
        return [(wp + i) % n for i in range(k)]

    def _side_room(self, ref, wp, side, span=None):
        """シフト先に何m出せるか。先読み窓の最も狭い1点で決める。

        span を渡すと先読み距離を差し替えられる（影計測用。既定は cfg の固定値＝挙動不変）。
        """
        cfg = self.cfg
        idx = self._window(ref, wp, cfg.side_room_m if span is None else span)
        if side > 0:
            return max(0.0, float(np.min(ref.ub[idx])) - cfg.side_room_clearance)
        return max(0.0, -float(np.max(ref.lb[idx])) - cfg.side_room_clearance)

    def _kappa_limit(self, gain):
        """稼げる速度差と詰まり時間から、許す曲率上限を連続的に開放する。"""
        cfg = self.cfg
        if self._since >= cfg.stale_time and self.state == self.FOLLOW:
            return cfg.kappa_hard_max
        t = (gain - cfg.ot_gain_min) / max(cfg.ot_gain_full - cfg.ot_gain_min, 1e-6)
        t = min(max(t, 0.0), 1.0)
        return cfg.kappa_max + t * (cfg.kappa_hard_max - cfg.kappa_max)

    # ------------------------------------------------------------------
    def update(self, ref, state, cte, head, rivals, dt, v_corner_limit):
        """1周期ぶん更新して (speed_cap, lateral_offset, 診断文字列) を返す。"""
        cfg = self.cfg
        total_s = float(ref.s[-1] + (ref.s[1] - ref.s[0]))
        ego_wp, ego_s, ego_lat = self._project(ref, state[0], state[1])
        v = state[3]
        self._since += dt
        self._clock += dt

        self.lane = None
        lead = self._find_lead(ref, ego_s, ego_lat, rivals, total_s) if rivals else None
        # 【側ラッチの寿命・2026-08-26】状態遷移ではなく **lead の連続不在**で切る。
        # ここで一括して管理するので、ゲートの枝（FOLLOW 側）に居ない tick でも進む。
        if self._hold_shadow_block_t > 0.0:      # 影専用（指令には一切効かない）
            self._hold_shadow_block_t = max(0.0, self._hold_shadow_block_t - dt)
        if self._hold_block_t > 0.0:
            self._hold_block_t = max(0.0, self._hold_block_t - dt)
            if lead is None:
                self._hold_block_idle += dt
                if self._hold_block_idle > _GATE_LATCH_GRACE_SEC:
                    self._hold_block_t = 0.0      # 相手が居なくなった＝別エピソード
            else:
                self._hold_block_idle = 0.0
        if self._gate_latch_side != 0.0:
            self._gate_latch_t += dt
            self._gate_latch_idle = 0.0 if lead is not None else self._gate_latch_idle + dt
            if self._gate_latch_t > cfg.gate_latch_sec \
                    or self._gate_latch_idle > _GATE_LATCH_GRACE_SEC:
                self._gate_latch_side = 0.0
                self._gate_latch_t = 0.0
                self._gate_latch_idle = 0.0
        if cfg.overlap_probe and rivals and lead is not None \
                and self._overlapped(ref, ego_s, ego_lat, rivals, total_s,
                                     span=max(cfg.overlap_hold_m, 3.0)):
            self.probe_lead_sec += dt

        # ---- 追い越し中 ----
        if self.state == self.OVERTAKE:
            self._slow_since = self._slow_since + dt if v < cfg.abort_speed else 0.0
            abort = (self._slow_since >= cfg.abort_time or abs(head) > cfg.abort_head_err)
            done = lead is None or lead[0] > cfg.finish_margin + cfg.lookahead
            # 【★継続ゲート】抜ける側の幅が要求を割ったら畳む。既定 OFF。
            # ⚠️ 落とすのは **相手が並走窓の外に居るときだけ**（上のコメント参照）。
            # ⚠️ この tick は cap=inf のまま返る（次の tick から FOLLOW の ACC が効く）。
            #    33ms の猶予で、`_target_offset` は既存のランプに乗せて 0 へ戻す
            #    （即 0 書きにすると舵が跳ねる）。
            hold_drop = False
            # 【★畳み帯】地図で固定した帯に入ったら畳む。`pass_gate_hold` とは独立。
            if self._hold_ban_bands and lead is not None and not (abort or done) \
                    and self._in_ban(ego_s, self._hold_ban_bands) \
                    and abs(self._target_offset) > 0.05 \
                    and abs(lead[0]) > cfg.overlap_active_m \
                    and lead[2] >= cfg.commit_ban_rival_min \
                    and self._hold_block_t <= 0.0:
                hold_drop = True
                self.gate_hold_band_n += 1
                self.gate_hold_log = (
                    f"🛑帯畳み s={ego_s:.0f} off={self._target_offset:+.2f} "
                    f"lead={lead[0]:.1f}m/{lead[2]:.1f}m/s v={v:.1f}")
                self._enter(self.FOLLOW)
                self._target_offset = 0.0
                self._hold_block_t = cfg.gate_hold_cooldown_sec
                self._hold_block_idle = 0.0
            if not hold_drop and (cfg.pass_gate_hold or cfg.pass_gate_hold_shadow) \
                    and cfg.pass_gate_need > 0.0 \
                    and lead is not None and not (abort or done):
                g_l, _l_lat, spd_l = lead
                # 「抜けない相手か」を連続秒で判定（生の速度差・下限で潰さない）。
                # ヒステリシス: 一度「抜けない」と見たら **入り閾 + hyst** を超えるまで保つ。
                # 二値だと rel が閾の上下で揺れるたびに積算が 0 に戻り、run77 のように
                # rel≈0.0 で揺れている相手でも「連続」が成立しない。
                rel_now = ((v_corner_limit if cfg.gate_hold_rel_use_limit else v)
                           - spd_l)
                thr = cfg.gate_hold_rel_mps + (
                    cfg.gate_hold_rel_hyst if self._hold_slow_t > 0.0 else 0.0)
                self._hold_slow_t = self._hold_slow_t + dt if rel_now < thr else 0.0
                rel_ok = (cfg.gate_hold_rel_mps <= 0.0
                          or (self._hold_slow_t >= cfg.gate_hold_rel_sec
                              and spd_l >= cfg.gate_hold_rival_min))
                side_now = math.copysign(1.0, self._target_offset) \
                    if abs(self._target_offset) > 0.05 else 0.0
                if side_now != 0.0 and abs(g_l) > cfg.overlap_active_m:
                    L_hold = pass_length(v, spd_l, cfg)
                    room_hold = self._side_room(ref, ego_wp, side_now, span=L_hold)
                    need_hold = cfg.pass_gate_need - cfg.pass_gate_hold_hyst
                    # 近傍（既定 0.0＝無効）。足りなければ rel/rival_min をバイパスする。
                    near_bad = False
                    if cfg.gate_hold_near_m > 0.0:
                        near_bad = self._side_room(
                            ref, ego_wp, side_now,
                            span=cfg.gate_hold_near_m) < need_hold
                    if ((rel_ok and room_hold < need_hold) or near_bad) and not (
                            cfg.pass_gate_hold_shadow and not cfg.pass_gate_hold
                            and self._hold_shadow_block_t > 0.0):
                        if cfg.pass_gate_hold:
                            hold_drop = True
                            self.gate_hold_n += 1
                            self.gate_hold_sec += dt   # 実際に畳んだ秒だけ積む
                        else:
                            # 影: 数えて記録するだけ。状態も目標も一切触らない。
                            self.gate_hold_shadow_n += 1
                            self._hold_shadow_block_t = cfg.gate_hold_cooldown_sec
                        self.gate_hold_log = (
                            ("🛑継続落ち " if cfg.pass_gate_hold else "🛑影 畳むはず ") +
                            ("近傍 " if near_bad else "") +
                            f"s={ego_s:.0f} side={side_now:+.0f} "
                            f"L={L_hold:.1f}m 幅={room_hold:.2f}<{need_hold:.2f} "
                            f"lead={g_l:.1f}m/{spd_l:.1f}m/s off={self._target_offset:+.2f} "
                            f"rel={rel_now:+.1f}m/s(v={v:.1f} 上限={v_corner_limit:.1f})")
                if hold_drop:
                    self._enter(self.FOLLOW)
                    self._target_offset = 0.0
                    self._hold_block_t = cfg.gate_hold_cooldown_sec
                    self._hold_block_idle = 0.0
                    self._hold_slow_t = 0.0    # 次の着手は改めて判定し直す
            if abort or done:
                self._enter(self.FREE)
                self._target_offset = 0.0
            self._ramp(dt)
            # 【寄り切るまでは車間管理を残す・2026-08-13】
            # 従来は OVERTAKE に入った瞬間から無条件 cap=inf だった（「抜くのだから
            # 速度は落とさない」）。だがこれは **まだ相手の真後ろに居る間も
            # 全開で詰めてよい** ことを意味し、突っ込んでから急減速する形になる。
            # 実測（isolated で仕掛けを14m->20mに早めたとき）: 最低v 5.23 -> 3.54、
            # 相手より遅い時間 7.6% -> 9.7% と退行した。早く仕掛けるほど
            # 「ACC の無い区間」が長くなるので、この副作用が効いてくる。
            # 横に寄り切るまでは FOLLOW と同じ cap を残し、寄り切ってから開放する。
            cap = float("inf")
            # ⚠️【2026-08-24 削除】ここには `overtake_acc_until_clear` に囲まれた
            #    追い越し中の ACC ブロックがあった。この旗は **env にも yaml にも無く
            #    恒久 False** で、中の `no_fallback_while_passing`（既定 True）と
            #    `ramped_min_gap_m` は**生まれてから一度も実行されていない**
            #    （[[dead_knobs_are_a_pattern]] / [[ramped_min_gap_is_unreachable]]）。
            #    「配線はあるのに枝の入れ子で死んでいる」形で、FAST リリースの効果を
            #    誤って帰属させた原因でもあるので、丸ごと消す。**挙動は変わらない。**
            #    縦の保護が要るなら、下の到達可能な `pass_min_gap_m` の枝で行う。
            # 【A: 到達可能な縦の保護・2026-08-24】上のブロックは
            # `overtake_acc_until_clear`（恒久 False・env 無し）に閉じ込められていて
            # **一度も実行されない**。ここは**その外**なので必ず評価される。
            # 既定 0.0 ＝ cap は inf のまま＝挙動不変。
            # 【影計測: 縦の保護を TTC で切る・2026-08-25】指令は一切変えない。
            # 今朝の `pass_min_gap_m=4.0` は **40秒地点 -40.9m** で否決したが、機構は正しかった。
            # 実測 run63（測定史上最良 308.4秒）の唯一の削れる失点 = この形:
            #     t=167 OVERTAKE lead 12.8m/**7.1**m/s cap=∞ off=+1.56（着手＝ACCが外れる）
            #     t=173 OVERTAKE lead 12.4m/**1.8**m/s cap=∞（相手が急減速）
            #     t=180 OVERTAKE lead  5.0m/3.5m/s     ＝ 12.4→5.0m まで詰めて接触罰 10秒
            # 否決版が発進で高くついた理由は「距離」で切っていたから:
            #     発進  自車3.0 / 相手3.0（**加速中**）→ 接近≈0 なのに gap が小さいので cap が張り付く
            #     run63 自車7-9 / 相手1.8（**急減速**）→ 接近 5-7m/s
            # ＝ 両者を分けるのは**接近速度（TTC）**。ここでは発火する秒だけを数える。
            #    発進窓（走行40秒以内）で 0 に近ければ、否決の代償は消えている見込み。
                # 【影計測: 先読みを相対速度長にすると判定がどう変わるか・2026-08-25】指令は変えない。
            # ⚠️ 「固定15mが発進の着手を拒否する」は**地図で否定**した（s=45-57 の着手は 15m 窓でも
            #    右が 3.46-5.20m あり通る）。効くのは逆で、**s=58 以降の短い追い越しを固定長が捨てている**
            #    （s=58.8: L15 は 1.90 ❌ / L8 は 4.42 ✅）。＝ この処置は着手が**増える**方向。
            # 【統合ゲートの影計測・2026-08-25】指令は一切変えない。
            # 「**マニューバ長のあいだ 2.50m を保つ側があるときだけ着手する**」を影で評価する。
            #   2.50 = 接触1.85（実測）+ 自車半幅0.65 ／ 長さ = 相対速度長（固定15mではない）
            # ⚠️ 第一の目的は「**発進の d3 着手が生き残るか**」。run63（最良308.4秒）は
            #    s=55 で d3 を抜き切っており、そこが消えると TTC 版と同じ代償を払う。
            #    だから発進窓（走行40秒以内）を分けて数える。
            if cfg.gate_shadow_need > 0.0 and lead is not None and not (abort or done):
                g_g, llat_g, lspd_g = lead
                L_g = pass_length(v, lspd_g, cfg)
                side_g = 1.0 if llat_g <= 0.0 else -1.0
                need_g = required_offset(llat_g, side_g, cfg)
                room_fix = self._side_room(ref, ego_wp, side_g)
                room_rel = self._side_room(ref, ego_wp, side_g, span=L_g)
                ok_now = room_fix >= need_g                     # 現行のゲート
                ok_new = room_rel >= cfg.gate_shadow_need       # 統合ゲート
                if ok_now and not ok_new:
                    self.gate_block_sec += dt
                    if self._clock < 40.0:
                        self.gate_block_start_sec += dt
                    self._gate_log = (f"s={ego_s:.0f} v={v:.1f} 相手={lspd_g:.1f} "
                                      f"L={L_g:.1f}m 幅={room_rel:.2f}<{cfg.gate_shadow_need:.2f}")
                elif (not ok_now) and ok_new:
                    self.gate_open_sec += dt
            if cfg.pass_len_shadow and lead is not None and not (abort or done):
                g_l, llat_l, lspd_l = lead
                L_rel = pass_length(v, lspd_l, cfg)
                self.pass_len_sum += L_rel * dt
                self.pass_len_sec += dt
                side_l = 1.0 if llat_l <= 0.0 else -1.0
                need_l = required_offset(llat_l, side_l, cfg)
                r_fix = self._side_room(ref, ego_wp, side_l)
                r_rel = self._side_room(ref, ego_wp, side_l, span=L_rel)
                if (r_fix < need_l) and (r_rel >= need_l):
                    self.pass_len_relax_sec += dt      # 固定は拒否・相対は許可（取り分）
                elif (r_fix >= need_l) and (r_rel < need_l):
                    self.pass_len_tighten_sec += dt    # 固定は許可・相対は拒否（代償）
            if cfg.pass_ttc_shadow_sec > 0.0 and lead is not None and not (abort or done):
                g_s, llat_s, lspd_s = lead
                closing = v - lspd_s
                if (abs(ego_lat - llat_s) < cfg.pass_clearance and closing > 0.5
                        and g_s / max(closing, 1e-3) < cfg.pass_ttc_shadow_sec):
                    self.ttc_diff_sec += dt
                    if self._clock < 40.0:
                        self.ttc_start_sec += dt
            # 【★処置: 追い越し中の縦の保護を TTC で切る・2026-08-25】既定 0.0 ＝ 挙動不変。
            # 影計測（3台グリッド2本）: 発火 **12.2 / 12.1秒**・うち発進窓 **0.9 / 0.9秒**。
            # ＝ 今朝の距離版（`pass_min_gap_m=4.0`・40秒地点 **-40.9m** で否決）の代償が消えている。
            # 相手より遅くはしない（cap = 相手速度）。詰めないが下がりもしない
            # （2026-08-13 に「下がる」で否決された挙動には戻さない）。
            if cfg.pass_ttc_sec > 0.0 and lead is not None and not (abort or done):
                g_t, llat_t, lspd_t = lead
                closing_t = v - lspd_t
                if (abs(ego_lat - llat_t) < cfg.pass_clearance and closing_t > 0.5
                        and g_t / max(closing_t, 1e-3) < cfg.pass_ttc_sec):
                    cap = min(cap, max(lspd_t, 0.0))
                    self.ttc_hold_sec += dt
            if cfg.pass_min_gap_m > 0.0 and lead is not None and not (abort or done or hold_drop):
                g, llat, lspd = lead
                if abs(ego_lat - llat) < cfg.pass_clearance:
                    # 横が寄り切っていない間は `pass_min_gap_m` までしか詰めない。
                    # ⚠️ `max(..., lspd)` が要: これが無いと相手より遅い指令になり
                    #    「下がってから横へ出る」往復になる（2026-08-13 の否決の原因）。
                    cap = min(cap, pass_gap_cap(g, lspd, cfg))
            extra = None
            if cfg.rival_bound_m > 0.0 and lead is not None and not (abort or done or hold_drop):
                self.lane = self._rival_lane(ref, ego_lat, lead, dt)
                if self.lane is not None:
                    extra = ["境界化" + ("・楕円解除" if self.lane["skip_obstacle"] is not None else "")]
            return cap, self.offset, self._diag(lead, cap, extra)

        # ---- 前に誰も居ない ----
        if lead is None:
            # 【並走中は「線へ戻れ」を出さない・2026-08-23】既定 0.0 ＝ 従来動作。
            # ⚠️ `_find_lead` は `ds <= 0.0` で相手を落とすので、**並走した瞬間に
            #    lead が消え FREE へ落ち、`_target_offset = 0.0`＝「線へ戻れ」を指令する**。
            #    ところが線の上には相手が居る。ソルバは「線へ戻れ」と「そこに他車が居る」
            #    の板挟みになり、`w_obs` の下で**最小コスト解が停止**になる。
            # 実測（クラウド run45・t=234s・s=156→171・**15.6秒**・最低速度 0.15m/s）:
            #    t=236 自車 e_y=+2.11 / d3 e_y=+0.56 / Δs=0.0 中心間1.71m ＝ 完全に並走
            #    t=238 **Δs=-1.0 ＝ 既に相手の前に出ている**のに、そこから8秒 0.3-0.4m/s で這う
            #    その間の戦術層は `FREE lead=なし cap=∞ off=+0.00/+0.00` ＝ cap を掛けていない。
            #    減速はソルバ側で、原因は `off=+0.00`（線へ戻れ）だった。
            #    壁には当たっていない（左0.95m 空き）。
            # ⚠️ 保持するのは**既に自車が物理的に占有している位置**なので、
            #    新たに壁へ寄せることはない（安全側）。
            # 【並走中は相手を空ける側へ目標を書く（能動版）・2026-08-24】
            # 既定 0.0 ＝ 挙動不変。**保持版(overlap_hold_m)の後継**で、あちらが
            # 効かなかった理由（目標が既に 0.0 なら「0 を保つ」＝ BASE と同一指令。
            # 診断17標本のうち10が `off=+0.00/+0.00`）をここで塞ぐ。
            # 影計測（4本・指令を変えずに数えた）:
            #     窓（lead無し＆|Δs|<=3m） **17.4秒/戦**・うち**有効秒 100%**
            #     必要シフト 平均 **1.07m**・走路の余裕が飲めるのは **50%**
            #     窓の中は 45-87% が v<4 ＝ **窓内 v<4 は 2.84秒/周**（全 v<4 の16%）
            #     ＝ 取り分の上限 2.84、幾何を考えた現実的な上限 **1.4秒/周**
            # ⚠️ 側は**いま自分が寄っている側を優先**する（相手の逆で毎tick決め直すと、
            #    相手の横位置が数cm ゼロをまたぐたびに目標が±で振れる。
            #    memory: [[side_swap_overrides_onto_rival]] と同型の事故）。
            if cfg.overlap_active_m > 0.0 and rivals:
                pr = self._overlap_probe(ref, ego_wp, ego_s, ego_lat, rivals, total_s,
                                         span=cfg.overlap_active_m)
                if pr is not None:
                    want, need, room, r_lat, r_wp = pr
                    # 【真横でも lane を保つ・2026-08-25 A/B(v1) の穴】
                    # v1 は OVERTAKE 中しか lane を作らなかった。並んだ瞬間に `_find_lead` が
                    # 相手を落として FREE（並走回避）になり、lane が消えて楕円(1.8m)が戻る。
                    # 実測（ABBA 4対4）: 相手が前に居る間の膠着 5.7→5.5秒（不変）、
                    # **真横の膠着 4.9→12.1秒**（横差 1.5-1.9m＝楕円の内側で這う）。
                    # 既に横に出切っていて相手の所に幅があるなら、真横でも lane を張り楕円を外す。
                    if cfg.rival_bound_m > 0.0:
                        self.lane = self._beside_lane(ref, ego_s, ego_lat, rivals, total_s,
                                                      span=cfg.overlap_active_m, dt=dt)
                    if abs(self.offset) > 0.1 and self.offset * want < 0.0:
                        # いま寄っている側が相手の側でも、そちらに出せる余裕があるなら保つ
                        # ⚠️【2026-08-24 修正】旧実装はここを `_side_room`（走路境界のみ）で
                        #    判定していた。相手の占有を引かないので、**相手の居る側に
                        #    目標を書ける**＝ run49 で 384.7m 失った
                        #    [[side_swap_overrides_onto_rival]] と同型の穴だった。
                        #    room 版では**相手の所の残り幅**が非負のときだけ保つ。
                        keep = math.copysign(1.0, self.offset)
                        r2 = self._side_room(ref, ego_wp, keep)
                        ok = r2 >= need
                        if ok and cfg.lane_room_aware:
                            ok = self._slack_at(ref, r_wp, r_lat, keep) >= 0.0
                        if ok:
                            want, room = keep * min(need, r2), r2
                    side_now = math.copysign(1.0, want) if abs(want) > 0.05 else 0.0
                    if side_now != 0.0 and self._active_side != 0.0 \
                            and side_now != self._active_side:
                        self.active_flips += 1
                    self._active_side = side_now
                    self.active_sec += dt
                    if room >= need:
                        self.active_room_sec += dt
                    self._target_offset = want
                    self._ramp(dt)
                    if self.state != self.FREE:
                        self._enter(self.FREE)
                    return (float("inf"), self.offset,
                            self._diag(None, float("inf"), ["並走回避"]))
            # 【能動版の被覆率を影で測る・2026-08-24】指令は変えない。
            # ⚠️ 保持版（overlap_hold_m）は `_target_offset` を**書き換えないだけ**
            #    なので、目標が既に 0.0 なら BASE と同一指令＝無処置だった
            #    （診断17標本のうち10が `off=+0.00/+0.00`）。
            #    能動版は「相手を空ける側へ目標を**書く**」ので、BASE(0.0) と違う秒＝
            #    有効秒はここで数えられる。**先に被覆率を測ってから処置を決める。**
            if cfg.overlap_probe and rivals:
                pr = self._overlap_probe(ref, ego_wp, ego_s, ego_lat, rivals, total_s)
                if pr is not None:
                    want, need, room, _r_lat, _r_wp = pr
                    self.probe_sec += dt
                    if abs(want) > 0.05:
                        self.probe_eff_sec += dt
                        self.probe_shift += abs(want - self.offset) * dt
                        if room >= need:
                            self.probe_room_sec += dt
            if cfg.overlap_hold_m > 0.0 and rivals \
                    and self._overlapped(ref, ego_s, ego_lat, rivals, total_s):
                # 0.5秒以上あいたら別エピソードとして数える（他の枝を経由しても切れる）
                if self._clock - self._overlap_last > 0.5:
                    self.overlap_hold_n += 1
                self._overlap_last = self._clock
                self.overlap_hold_sec += dt
                if abs(self._target_offset) > 0.05:
                    self.overlap_hold_eff_sec += dt
                self._ramp(dt)   # _target_offset は書き換えない＝いまの寄せを保つ
                return (float("inf"), self.offset,
                        self._diag(None, float("inf"), ["並走保持"]))
            if self.state != self.FREE:
                self._enter(self.FREE)
            self._target_offset = 0.0
            self._ramp(dt)
            return float("inf"), self.offset, self._diag(None, float("inf"))

        gap, lat, rival_speed = lead
        self.lead_gap, self.lead_lat, self.lead_speed = gap, lat, rival_speed
        if self.state == self.FREE:
            self._enter(self.FOLLOW)

        # ---- 車間追従(ACC) ----
        target_gap = cfg.min_gap + cfg.time_gap * v
        # 【★停止車の後ろでは楕円の外で止まる・2026-08-26】0.0 で無効（＝挙動不変）。
        # run70（JST 04:18・382.3秒）: s=28-46 で **76.6秒**。3周目に d3 が s≈35 で停止し、
        # その後ろ **1.0-2.0m** で詰み、同一エピソードで脱出 **8回**。
        # ⚠️ 戦術層は既に 3.0m を保てと言っている（`target_gap = min_gap 3.0 + time_gap·v`、
        #    gap<3.0 なら cap=0）。**それでも実測の最接近は 0.00-1.87m** ＝ cap はソフトな目標で、
        #    慣性と追従誤差で**オーバーシュートして楕円（縦 2.6m）の中に入る**。
        #    楕円の中に入ると脱出でも出られない（後退 3.0m でも足りず run70 の 76.6秒）。
        # ＝ オーバーシュートしても楕円の外に残るよう、**停止車のときだけ目標車間を広げる**。
        # オフライン計測（ローカル3本）: 楕円の中に居た秒 **0.1 / 4.8 / 6.4**、
        #   **発進窓（40秒）は 0.0**（＝発進を壊さない）。最接近縦 0.00 / 0.70 / 1.87m。
        if cfg.stopped_min_gap_m > 0.0 and rival_speed < cfg.stopped_rival_mps:
            target_gap = max(target_gap, cfg.stopped_min_gap_m)
            self.stopped_gap_sec += dt
        cap = max(0.0, rival_speed + cfg.gap_kp * (gap - target_gap))

        # 抜く側を決める。相手の反対側で、かつ走路の余裕が大きいほうを選ぶ。
        # 相手が線の近くに居るときは前回の側を保つ。符号だけで決め直すと、
        # 相手が数cm揺れただけで目標が 2*stalk_offset 振れる（上のコメント参照）。
        # ⚠️【2026-08-24 削除】ここには `side_hysteresis_m` によるヒステリシスがあったが、
        #    既定 0.0 で**一度も有効化されたことがない**死に設定だった
        #    （[[ramped_min_gap_is_unreachable]]）。読み違いの元になるので消す。
        #    側の振れを抑えるなら、相手の占有を見る room 版（`lane_room_aware`）が本筋。
        side = 1.0 if lat <= 0.0 else -1.0
        room = self._side_room(ref, ego_wp, side)
        other = self._side_room(ref, ego_wp, -side)
        swap = other > room + 0.5   # 相手側でも明確に広ければそちらへ
        # 【相手の居る側へは入れ替えない・2026-08-23】既定 False ＝ 従来動作。
        # ⚠️ `_side_room` は `ref.ub/lb`（**走路境界だけ**）を見ており、
        #    **相手の占有を一切引いていない**。そのため上の入れ替えは、
        #    最初に正しく選んだ「相手の反対側」を、幾何的に広いという理由だけで
        #    **相手の上に**上書きする。
        # 実測（クラウド run44・発進のグリッド。前を d3・右を d2・左が壁の箱）:
        #    d2 は e_y=-3.54（右）→ side=左（正しい）。しかし
        #    左 2.45-0.85=**1.60m** 対 右 4.75-0.85=**3.90m** で 3.90>2.10 が成立し、
        #    **d2 の居る右へ入れ替わる**。その後 `_target_offset = side*stalk_offset(0.8)`
        #    で薄く寄せるので、箱の中で d2 に寄っていく。
        #    t=9s で d2 と中心間 **1.30m**（半幅0.65×2）＝真横接触。以後 t=6-18秒を
        #    1.39m/s に張り付き、40秒地点の走行距離が **87.5m**（良い回は 215.5m）。
        # ⚠️ `gap < stalk_dist` を条件に付けるのは、**相手が遠いときに幾何で広い側を
        #    取るのは正しい**から。近接時だけ禁じる。
        if cfg.side_swap_respects_rival and swap and gap < cfg.stalk_dist:
            rival_side = 1.0 if lat > 0.0 else -1.0
            if -side == rival_side:
                swap = False
                self._swap_blocked = True
        if swap:
            side, room = -side, other

        # 【寄せる側は「相手の体」で決める・2026-08-24 クラウド run49 で確認】
        # `_find_lead` は**いちばん近い1台**しか返さず、`_side_room` は走路境界しか
        # 見ない（相手の占有を引かない）。2台が横に並んで塞いでいるとき、
        # 「いちばん近い相手の反対側」は**もう1台が居る側そのもの**になる。
        # 実測（run49・s=150-167・8.7秒）:
        #     lead=d2（e_y-0.65・走行中）→ side=左。しかし左には**停止中の d3(e_y+0.35)**。
        #     追い越し地点の左の空きは 1.25m ＜ 車幅 1.30m ＝**通れない**。右は 3.33m。
        #     off=+0.80 を8.7秒出し続け、d3 の 0.26m 手前で楔 → 10秒静止 → 接触 →
        #     後退脱出。ラップ5 **99.6秒**（清走 50秒）・失点 **384.7m**。
        # ⚠️ 「両側に相手」のときは side=0 ＝ **寄せずに線上で車間を守る**。
        #    寄せた先に相手が居るより、線上で ACC したほうが必ず安全。相手が退いた
        #    時点で片側が空くので、そこから改めて寄せ直す（run49 では t=250 に右が空く）。
        # 0.0 で無効（既定＝従来動作）。
        # 【影計測: 接触距離は 1.30 でなく ≈1.85・2026-08-25】指令は一切変えない。
        # 真横の膠着秒の 60-90% が罰帯 1.30-1.48m/s ＝ **接触して張り付いている**（v<0.5 はほぼ0）。
        # 発進の実測も 中心間 1.74-1.80 で罰／1.86 で無罰。＝ `lane_min_clearance: 1.30`
        # （半幅の和＝理論値）は物理より **0.55m 小さく**、`_slack_at` の「通れる」は過大評価。
        # ここでは 1.30 と 1.85 の**両方**で判定し、**食い違う秒**を数える。これが取り分の上限で、
        # ほぼ 0 なら A/B を走らせない（今日3回それで無情報を掴んでいる）。
        if cfg.lane_pick_m > 0.0 and cfg.clearance_shadow_m > 0.0:
            for sg in (side, -side):
                b_now = self._side_blocked(ref, sg, cfg.lane_pick_m)
                sl_shadow = self._side_slack(ref, sg, cfg.lane_pick_m,
                                             clearance=cfg.clearance_shadow_m)
                b_shadow = (sl_shadow is not None and sl_shadow < 0.0)
                if b_now != b_shadow:
                    self.clear_diff_sec += dt
                    break
        if cfg.lane_pick_m > 0.0 and self._side_blocked(ref, side, cfg.lane_pick_m):
            if not self._side_blocked(ref, -side, cfg.lane_pick_m):
                side, room = -side, self._side_room(ref, ego_wp, -side)
            else:
                side, room = 0.0, 0.0
            self.lane_pick_sec += dt
        if side != 0.0:
            self._last_side = side

        # FOLLOW 中は真後ろで待たず、抜ける側へ薄く寄せておく。本番の追突は2回とも
        # 真後ろ追従中に前走車が破綻したもので、縦の制動しか逃げ道が無かった。
        if gap <= cfg.stalk_dist and room >= cfg.stalk_offset:
            self._target_offset = side * cfg.stalk_offset
        else:
            self._target_offset = 0.0

        # ---- 追い越しの始動条件 ----
        need = required_offset(lat, side, cfg)
        # 【影計測: 追い越しの横目標が接触域の内側・2026-08-25】指令は一切変えない。
        # `pass_clearance: 1.7` は「中心間 1.7m」の意味だが、**実測の接触は ≈1.85m**
        # （真横の膠着秒の 60-90% が罰帯 1.30-1.48・発進は 1.74-1.80 で罰/1.86 で無罰）。
        # ＝ 指令どおり完璧に実行すると接触する。実測 cloud53 t=149/174 は自車が
        #    +1.21/+1.32m 寄って 1.18/1.26m まで詰めており、この逆算の結果と整合する。
        # ここでは 1.7 と shadow 値（例 1.9）の**両方**で `room < need` を評価し、
        # **判定が食い違う秒**を数える。これが「遠ざける」処置の取り分の上限。
        # ⚠️ これは4連敗した「もっと近くを通す」路線とは**逆向き**（安全側へ動かす）。
        if cfg.pass_clear_shadow_m > 0.0:
            need_shadow = required_offset(
                lat, side, dataclasses.replace(cfg, pass_clearance=cfg.pass_clear_shadow_m))
            if (room < need) != (room < need_shadow):
                self.pass_clear_diff_sec += dt
        gain = max(0.0, v_corner_limit - rival_speed)   # 抜いて稼げる速度差
        kappa_ahead = float(np.max(np.abs(
            ref.kappa[self._window(ref, ego_wp, cfg.kappa_window_m)])))

        reasons = []
        if side == 0.0:
            reasons.append("両側に相手")
        if getattr(self, "_swap_blocked", False):
            reasons.append("swap=禁止")
            self._swap_blocked = False
        if gap > cfg.trigger_dist:
            reasons.append("車間遠い")
        if self._since < cfg.commit_time:
            reasons.append("見極め中")
        # 【畳んだ直後は同じ相手へ着手し直さない・2026-08-27】上のコメント参照。
        if self._hold_block_t > 0.0:
            reasons.append(f"継続落ち直後({self._hold_block_t:.1f}s)")
            self.gate_hold_block_sec += dt
        # 【★地図の禁止帯では着手しない・2026-08-27】上のコメント参照。
        # 畳みは足さない（帯の手前で着手済みのものは従来どおり続ける）。
        # 【★同速の相手には着手しない】上のコメント参照。生の速度差で見る。
        if cfg.commit_rel_min_mps > 0.0:
            rel_raw = v - rival_speed
            thr = cfg.commit_rel_min_mps - (
                cfg.commit_rel_hyst if self._commit_rel_t > 0.0 else 0.0)
            self._commit_rel_t = self._commit_rel_t + dt if rel_raw >= thr else 0.0
            if self._commit_rel_t < cfg.commit_rel_sec \
                    and rival_speed >= cfg.commit_rival_min_mps:
                reasons.append(f"速度差不足(rel={rel_raw:+.1f} 相手={rival_speed:.1f})")
                self.commit_rel_block_sec += dt
        if self._ban_bands and self._in_ban(ego_s) \
                and rival_speed >= cfg.commit_ban_rival_min:
            reasons.append("禁止帯")
            self.commit_ban_sec += dt
        elif self._ban_bands and self._in_ban(ego_s):
            self.commit_ban_skip_sec += dt   # 遅い相手なので帯を外した秒（陽性対照）
        # 【★処置: 通り切れる場所でだけ着手する・2026-08-25】既定 0.0 ＝ 挙動不変。
        # 「**マニューバ長のあいだ 2.50m を保つ側があるときだけ着手する**」。
        #   幅 2.50 = 実測の接触距離 **1.85** + 自車半幅 0.65
        #   長さ    = 相対速度長（固定15mではない。相対速度の下限 1.0m/s・上限 15m）
        # 現行の `room < need`（need = pass_clearance 1.7 − |相手lat| ≒ **1.05m**）は
        # **実行すると接触する追い越しを許可している**（自車+1.05 / 相手−0.65 ＝ 分離 1.70 < 1.85）。
        # 影計測（20260825-220250・30Hz）: 拒否 13.7秒 ／ **発進窓 0.0秒** ／ 開放 0.1秒 ／
        #   先読み長 平均 9.8m ／ 拒否した tick の **89% が地図の「通れない帯」±5m に落ちる**
        #   （run63 型の着手 s=45-52 の拒否は **0**）。
        # ⚠️ 期待値は「**帯の中で抜こうとして楔る本を減らす**」であって「最良の本を速くする」ではない。
        #    待ちの実コストは約10秒（2m/s へ落ちた後の再加速 +3秒/10m を含む）。
        room_gate_log = None      # 🎯行に出すゲートの実測値（span=L の幅）
        L_gate_log = None
        if cfg.pass_gate_need > 0.0:
            # 【側ラッチ・2026-08-26】入替後の側を着手エピソード終了（＝FREE 遷移）まで保持。
            # 保持中は **入替を禁じる**（許すと latch 側が拒否されるたびに元へ戻り、
            # それが毎 tick 続く＝計測した往復そのものになる）。
            # `gate_latch_sec` は暴走時の安全弁で、切れたら通常の判定に戻す。
            latched = cfg.gate_latch_sec > 0.0 and self._gate_latch_side != 0.0
            if latched and side != self._gate_latch_side:
                side = self._gate_latch_side
                room = self._side_room(ref, ego_wp, side)
                need = required_offset(lat, side, cfg)
                self.gate_latch_sec_total += dt
            L_gate = pass_length(v, rival_speed, cfg)
            room_gate = self._side_room(ref, ego_wp, side, span=L_gate)
            room_gate_log, L_gate_log = room_gate, L_gate
            # 【影計測: 緩い版なら通ったか・2026-08-26】指令は変えない。
            # 出荷した 2.50 は `_side_room`（= ub − 0.85）に対する値なので、**生の幅 3.35m** 要求
            # ＝ 設計意図（生の幅 2.50 = 接触1.85 + 自車半幅0.65）より **0.85m 厳しい**。
            # 緩い版 = 「相手との分離が接触距離 1.85 を満たせるか」＝ room >= 1.85 − |相手lat|。
            # ⚠️ 厳しすぎれば**本当は通れた追い越しまで拒否**して待ちに化ける。その秒を数える。
            if cfg.gate_loose_shadow:
                need_loose = max(cfg.contact_sep_m - abs(lat), 0.0)
                if room_gate < cfg.pass_gate_need and room_gate >= need_loose:
                    self.gate_strict_only_sec += dt
                    self.gate_strict_only_log = (
                        f"📏影 厳しすぎ s={ego_s:.0f} room={room_gate:.2f} "
                        f"厳{cfg.pass_gate_need:.2f}/緩{need_loose:.2f} "
                        f"相手lat={lat:+.2f} L={L_gate:.1f}m")
            if room_gate < cfg.pass_gate_need:
                # 【★2026-08-26 20:30 修正: 反対側を試す】run75 の最大失点 **57.4秒**（s=302-311）:
                #   d3 がライン上に停止（0.1-0.3m/s）・相手が左 rlat=+1.79 → side は「相手の逆」で **右**
                #   → 右は幅 1.25 < 2.50 で拒否 → **左は room 3.05 で通れるのに見ない** → 57秒待った
                #   （+322 に相手が動いて初めて左で着手し解放）
                # ＝ ゲートは「既に選んだ側」にしか効かず、**反対側を試さない**という穴だった。
                # ⚠️ この穴は c8dd813（＝現在の出荷）にもある。run72/73/74 で出なかったのは
                #    狭い帯で止まった d3 に会わなかっただけ。
                other_gate = self._side_room(ref, ego_wp, -side, span=L_gate)
                if other_gate >= cfg.pass_gate_need and not latched:
                    # 反対側なら通り切れる → そちらへ入れ替えて着手する
                    side = -side
                    room = self._side_room(ref, ego_wp, side)
                    need = required_offset(lat, side, cfg)
                    self.gate_flip_n += 1
                    self._gate_latch_side = side   # 入れ替えた側をラッチする
                    self._gate_latch_t = 0.0
                    self._gate_latch_idle = 0.0
                elif rival_speed < cfg.stopped_rival_mps:
                    # 【止まった相手の後ろで両側とも拒否なら、無期限に待たない】
                    # 止まった車の後ろで待ち続けるより、狭い通過のほうが損が小さい（run75: 57秒）。
                    # ＝ ゲート導入前の判定（`room < need`）に落とす。
                    self.gate_stopped_bypass_sec += dt
                else:
                    reasons.append(f"通れない({L_gate:.0f}m先まで)")
                    self.gate_block_sec += dt
                # ⚠️ ON 腕でも **per-tick** の拒否行を出す（ピアの要求・2026-08-26）。
                #    solve 行は約6.7秒に1行なので、20m 幅の帯に帰属させるには粗すぎる。
                #    影計測のときだけ出していたので、A/B の ON 腕で「拒否の 89% が帯」を
                #    再確認できなかった。
                self.gate_block_log = (f"🚫通れない s={ego_s:.0f} side={side:+.0f} "
                                       f"L={L_gate:.1f}m 幅={room_gate:.2f}<{cfg.pass_gate_need:.2f} "
                                       f"相手={rival_speed:.1f}m/s")
        if room < need:
            # 【slack を添える・2026-08-25 ピアの指摘】「幅不足→0」を合格線にするとき、
            # **物理的に通れない場面（slack<0）で拒否するのは正しい**ので、そこまで
            # 0 にしてはいけない。room/need だけでは「通れる場面で拒否したのか」
            # 「通れないから拒否したのか」が切れないので、相手の所の残り幅を出す。
            sl = self._side_slack(ref, side, cfg.lane_pick_m) \
                if cfg.lane_pick_m > 0.0 else None
            if sl is None:
                reasons.append(f"幅不足{room:.2f}/{need:.2f}")
            elif cfg.rival_bound_m > 0.0 and sl >= 0.0:
                # 【通れるなら着手し、横目標は壁の余裕に収める・2026-08-25】
                # `need` は pass_clearance(1.7) から逆算した横シフト量で、相手の所の
                # 残り幅 slack が正でも `room < need` で拒否していた
                # （クラウド run61 6.5秒／run62 7.0秒＝「幅不足 通れた」）。
                # 境界化が有効なら横の間隔は半平面（rival_bound_m）が守るので、
                # 目標は room に収めて着手してよい。slack<0 は従来どおり拒否。
                need = min(need, room)
                self.bound_gate_sec += dt
            else:
                reasons.append(f"幅不足{room:.2f}/{need:.2f}(slack{sl:+.2f})")
                if sl >= 0.0:
                    # ★主指標: 通れるのに拒否した秒。ここが 0 になるのが合格。
                    self.narrow_passable_sec += dt
                else:
                    self.narrow_blocked_sec += dt
        if gain < cfg.ot_gain_min:
            reasons.append(f"速度差不足{gain:.1f}")
        if kappa_ahead > self._kappa_limit(gain):
            reasons.append(f"曲率{kappa_ahead:.3f}>{self._kappa_limit(gain):.3f}")
        if v < cfg.min_speed_floor:
            # 前が這っているなら自車の低速は「前のせい」なので床を外す（上のコメント）
            if lead is not None and cfg.stalled_lead_floor_skip > 0.0 \
                    and lead[2] <= cfg.stalled_lead_floor_skip:
                self.floor_skip_sec += dt
                # ⚠️ ピアの指摘（2026-08-25）: 「停止中」は「幅不足」と**併発**することが多い
                #    （run53: `見送り[幅不足1.45/1.60・停止中]`）。床を外しても幅で止まるなら
                #    この処置の取り分はゼロ。**外した秒のうち幅も足りていない割合**を数える。
                if room < need:
                    self.floor_skip_narrow_sec += dt
            else:
                reasons.append("停止中")
        if abs(head) > cfg.max_head_err:
            reasons.append("方位乱れ")

        if not reasons:
            # 【🎯着手ログ・2026-08-26 ピアと仕様合意】遷移の瞬間に1回だけ・**両腕で出す**。
            # ⚠️ これが無いと「帯の中で着手した本」を数えられない。`[mppi] solve` は約6.7秒に1行
            #    （6m/s で 40m）で、20m 幅の帯の判定には粗すぎる。
            # v と rlat を含めるのは、ログだけで L と帯の判定を**独立に再現**できるようにするため。
            if self.state != self.OVERTAKE:
                self.commit_log = (
                    f"🎯着手 s={ego_s:.0f} side={side:+.0f} v={v:.1f} "
                    f"lead={gap:.1f}m/{rival_speed:.1f}m/s rlat={lat:+.2f} "
                    f"L={pass_length(v, rival_speed, cfg):.1f}m "
                    f"room={room:.2f} need={need:.2f} rel={v - rival_speed:+.1f}"
                    # 【room と room_gate は別物・2026-08-26 ピアの指摘】
                    # `room` は既定 span（`side_room_m` 15m）の窓、`room_gate` は
                    # **相対速度長 L の窓**。窓が短いほど「最も狭い1点」は緩むので
                    # 必ず room_gate >= room。run79 の `s=74 room=1.05 L=9.2` が
                    # ゲート 2.50 を通ったのはこの差で、**素通しではない**。
                    # ⚠️ ただし「9.2m 先までは通れるが 15m 先は 1.05」＝ その先で
                    #    崩れる帯に入る形なので、継続ゲート（pass_gate_hold）が
                    #    進むにつれて窓に入れて畳む。着手の根拠をログから読めるよう両方出す。
                    + (f" room_gate={room_gate_log:.2f}(L{L_gate_log:.1f})"
                       if room_gate_log is not None else ""))
                self.commit_n += 1
            self._enter(self.OVERTAKE)
            self._target_offset = side * need
            self._slow_since = 0.0
            self._ramp(dt)
            return float("inf"), self.offset, self._diag(lead, float("inf"))

        self._ramp(dt)
        return cap, self.offset, self._diag(lead, cap, reasons)

    # ------------------------------------------------------------------
    def _rival_lane(self, ref, ego_lat, lead, dt):
        """OVERTAKE 中の先頭相手を半平面（走路境界）に落とす。通れない場面では None。

        side は自分が出している横目標の符号（OVERTAKE では必ず非零）。
        通れるか（slack>=0）は**相手の所**の残り幅で見る（[[free_width_depends_on_where_you_measure]]）。
        楕円の解除は横に出切ってから（それまでは真後ろからの追突を楕円が守る）。
        """
        cfg = self.cfg
        side = math.copysign(1.0, self._target_offset) if abs(self._target_offset) > 1e-6 else 0.0
        if side == 0.0 or not self._blockers:
            return None
        k = int(np.argmin([b[0] for b in self._blockers]))
        ds, lat, lspd, wp = self._blockers[k]
        if self._slack_at(ref, wp, lat, side) < 0.0:
            return None
        n = len(ref.x)
        spacing = max(1e-3, float(ref.s[1] - ref.s[0]))
        ahead = int(math.ceil((lspd * cfg.rival_bound_span_s + 3.0) / spacing))
        mask = np.zeros(n, dtype=bool)
        for j in range(-2, ahead + 1):
            mask[(int(wp) + j) % n] = True
        beside = abs(ego_lat - lat) >= cfg.rival_bound_m
        self.bound_sec += dt
        if beside:
            self.bound_skip_sec += dt
        return dict(mask=mask, side=side, bound=lat + side * cfg.rival_bound_m,
                    skip_obstacle=self._blocker_idx[k] if beside else None,
                    rival_lat=lat, rival_wp=int(wp))

    def _beside_lane(self, ref, ego_s, ego_lat, rivals, total_s, span, dt):
        """真横（|Δs|<=span）の相手のうち、自分が既に横に出切っている側に lane を張る。

        条件: 横差 |ego_lat − lat_r| >= rival_bound_m（出切っている）かつ、自分の側で
        相手の所の残り幅 slack >= 0（通れる）。満たす相手が居なければ None。
        楕円はその相手だけ外す（skip_obstacle）。真後ろ/真前の相手は対象外（|Δs| で切る）。
        """
        cfg = self.cfg
        best = None
        for ri, (rx, ry, rvx, rvy) in enumerate(rivals):
            wp, s_, lat = self._project(ref, rx, ry)
            ds = s_ - ego_s
            if ds < -total_s / 2.0:
                ds += total_s
            elif ds > total_s / 2.0:
                ds -= total_s
            if abs(ds) > span:
                continue
            sep = ego_lat - lat
            if abs(sep) < cfg.rival_bound_m:
                continue                                  # まだ出切っていない＝楕円に任せる
            side = math.copysign(1.0, sep)
            if self._slack_at(ref, wp, lat, side) < 0.0:
                continue                                  # 自分の側に幅が無い
            if best is None or abs(ds) < abs(best[0]):
                best = (ds, lat, wp, ri, side, math.hypot(rvx, rvy))
        if best is None:
            return None
        ds, lat, wp, ri, side, lspd = best
        n = len(ref.x)
        spacing = max(1e-3, float(ref.s[1] - ref.s[0]))
        ahead = int(math.ceil((lspd * cfg.rival_bound_span_s + 3.0) / spacing))
        mask = np.zeros(n, dtype=bool)
        for j in range(-3, ahead + 1):
            mask[(int(wp) + j) % n] = True
        self.bound_sec += dt
        self.bound_skip_sec += dt
        return dict(mask=mask, side=side, bound=lat + side * cfg.rival_bound_m,
                    skip_obstacle=ri, rival_lat=lat, rival_wp=int(wp))

    def _enter(self, s):
        if s != self.state:
            self.state = s
            self._since = 0.0
            # 【★2026-08-26 修正: ここでラッチを解かない】
            # 以前は `s == self.FREE` で解いていたが、`_enter(FREE)` は **1 tick でも
            # lead を失えば**呼ばれる。lead が `lookahead` の縁で明滅する（停止・低速の
            # 相手の後ろ）と毎回解けて入れ替わり、`gate_latch_sec=3.0` でも
            # **1つの solve 窓に入替 4回**が出ていた（20260826-215108 の実測）。
            # 解除は `update()` の頭で「lead を失った状態が `_GATE_LATCH_GRACE_SEC`
            # 続いたとき」と「`gate_latch_sec` を超えたとき」の2条件で行う。

    def _ramp(self, dt):
        step = self.cfg.offset_rate * dt
        d = self._target_offset - self.offset
        self.offset += max(-step, min(step, d))

    def _diag(self, lead, cap, reasons=None):
        cap_s = "∞" if cap == float("inf") else f"{cap:.1f}"
        lead_s = "なし" if lead is None else f"{lead[0]:.1f}m/{lead[2]:.1f}m/s"
        r = ("・".join(reasons)) if reasons else "-"
        return (f"{self.state} lead={lead_s} cap={cap_s} "
                f"off={self.offset:+.2f}/{self._target_offset:+.2f} 見送り[{r}]")
