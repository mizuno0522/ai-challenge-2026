# MPPI 制御スタック

**現行の提出制御器は MPPI**（`CONTROL_STACK=mppi` が launch の既定）。MPC は
`CONTROL_STACK=mpc` で起動する対抗馬として残してあり、MPPI の検証相手として使う。

この文書は MPPI の配線・戦術層・定数・既知の欠陥を書く。MPC 側の設計は
`docs/spec/mpc-integration.md`、他車が居るときの層全体は
`docs/spec/traffic-behavior.md` を見ること。

---

## ⚠️ bt_navigator の判断は MPPI に届かない

これが構成上いちばん間違えやすい点。

| | MPC | MPPI |
|---|---|---|
| 購読する経路 | `/planning/scenario_planning/trajectory` | **`/planning/scenario_planning/raw_trajectory`** |
| bt_navigator の横オフセット | 経路に焼き込まれて届く | **届かない**（raw を見るため） |
| 戦術（追い越し・車間・見送り） | bt_navigator | **`core/race_tactics.py`（MPPI 自前）** |
| 脱出 | 共有（`/control/mpc/escape_command` + `EscapeExecutorMixin`） | 共有 |

`MPPI_USE_BT_TACTICS` は既定 `false`。したがって bt_navigator 側の
`min_overtake_clearance` / `live_allowed` / `🤝横に出切るまで詰めない` /
`🛑EmergencyStop` / `lateral_response_sec` は **MPPI の走行に一切効かない**。

**ログを読むときの帰結**: `bt_navigator` の `🔄Overtaking` / `📤出力` / `🛑` 行は
MPPI 走行では**参考情報ですらなく、別系統の内部状態**。MPPI の挙動を論じるときは
`[mppi]` 行だけを読むこと。過去に bt_navigator の `blocking_gap` を MPPI の
判断根拠と取り違えた例がある（実際に相手が24m先に居るのに 171.7m と出ていた。
これは bt_navigator 側の弧長投影が折り目で飛ぶ既知の不具合で、MPPI とは無関係）。

`applied_offset`（bt_navigator が適用した横オフセット）を MPPI が読むのは
**BT 戦術フラグが true のときだけ**で、既定は false。

**脱出だけは共有**なので、脱出の挙動は両スタックで同じ。⚠️ ただし脱出の**判断**は
bt_navigator が持ち `/control/mpc/escape_command` で配る（`EscapeExecutorMixin` は
**実行**側）。**MPPI 構成でも bt_navigator は起動している**（`reference.launch.xml:242`・制御スタックとは独立）— 動かしているのは
脱出の判断だけで、追い越し・車間・緊急停止の判断は MPPI に届いていない。

---

## 構成

```
CONTROL_STACK=mppi （既定）
  mppi_controller  ← raw_trajectory を購読、control_cmd を直接 publish
                     セレクタも MPC も起動しない
  core/mppi.py         サンプリング最適化の本体（コスト・境界・障害物）
  core/race_tactics.py 戦術層（FREE / FOLLOW / OVERTAKE と横オフセット）
  core/escape_executor.py 脱出（MPC と共有）

CONTROL_STACK=mpc
  control_selector + mpc_controller (+ mppi_controller を緊急枝として)
```

⚠️ `CONTROL_STACK` の既定は **launch では `mppi`・ノード側の
`environ.get("CONTROL_STACK", ...)` でも `mppi`** に揃えてある。過去に
launch が `mppi`・ノードが `mpc` で食い違い、**クラウドで車が動かない**事故を
起こしている。`make eval` は compose が環境変数を注入するため**この不一致を
再現できない**。3箇所（launch / ノード / `docker-compose.yml`）を必ず揃えること。

---

## 戦術層 `core/race_tactics.py`

状態は `FREE` / `FOLLOW` / `OVERTAKE` の3つ。毎tick `update()` が
`(速度上限, 横オフセット, 診断)` を返す。

### 前走車の選び方 `_find_lead`

```python
if ds <= 0.0 or ds > cfg.lookahead:      # lookahead = 20.0 m
    continue
if min(abs(lat), abs(lat_pred)) > cfg.lane_halfwidth + abs(ego_lat):
    continue                              # lane_halfwidth = 1.6 m
```

横位置は `lead_predict_time = 1.5秒` ぶん外挿してから判定する。

⚠️ **`ds <= 0` で除外するので、並走中・後方の相手は戦術層から見えない**。
これは既知の欠陥（後述）。

### 車間追従（FOLLOW）

```python
target_gap = cfg.min_gap + cfg.time_gap * v      # 3.0 + 0.45 * v
cap        = max(0.0, rival_speed + cfg.gap_kp * (gap - target_gap))   # gap_kp = 0.8
```

`gap <= stalk_dist(18.0)` かつ抜ける側に `stalk_offset(0.8)` 以上の余裕があれば、
真後ろで待たず**抜ける側へ薄く寄せておく**。本番の追突は2回とも真後ろ追従中に
前走車が破綻したもので、縦の制動しか逃げ道が無かったため。

### 抜く側の決め方

```python
side  = 1.0 if lat <= 0.0 else -1.0        # まず相手の反対側
room  = self._side_room(ref, ego_wp,  side)
other = self._side_room(ref, ego_wp, -side)
if other > room + 0.5:                      # 幾何的に明確に広ければそちらへ
    side, room = -side, other
```

⚠️ `_side_room` は `ref.ub/lb`（**走路境界だけ**）を見ており、**相手の占有を
一切引いていない**。そのため上の入れ替えが、正しく選んだ「相手の反対側」を
**相手の居る側へ上書き**することがある（後述）。

### 始動条件

全部が偽のときだけ `OVERTAKE` へ入る。ひとつでも真なら見送りで、その理由が
`見送り[...]` に出る。

| 条件 | 定数 | 既定 |
|---|---|---|
| 車間遠い | `trigger_dist` | 14.0 m |
| 見極め中 | `commit_time` | 0.6 s |
| 幅不足 | `required_offset(lat, side)` | — |
| 速度差不足 | `ot_gain_min` | 1.2 m/s |
| 曲率 | `kappa_max` / `kappa_hard_max` | **0.20 / 0.28** |
| 停止中 | `min_speed_floor`（**自車速**） | 1.2 m/s |
| 方位乱れ | `max_head_err` | 0.6 rad |

曲率の上限は `gain`（抜いて稼げる速度差）で `kappa_max` から `kappa_hard_max` まで
連続的に開放される。`FOLLOW` が `stale_time(5.0秒)` 続いたら即 `kappa_hard_max`。

---

## 主要パラメータ（launch の既定・すべて env で上書き可）

| env | パラメータ | 既定 | 備考 |
|---|---|---|---|
| `CONTROL_STACK` | — | `mppi` | 3箇所で揃えること |
| `MPPI_KAPPA_MAX` | `kappa_max` | **0.20** | K28 で 0.13 から引き上げ |
| `MPPI_KAPPA_HARD` | `kappa_hard_max` | **0.28** | 同上（0.20 から） |
| `MPPI_AY_MAX` | `ay_max` | 11.5 | **16 は否決**（隅余裕）・**15 は判定不能**。⚠️ 下記 |
| `MPPI_BOUND_CLEAR` | `track_bound_clearance` | 0.85 | ⚠️ 下記 |
| `MPPI_W_PROG` | `w_prog` | 1.0 | 150 は**否決済み**（前方接触が増える） |
| `MPPI_NO_FALLBACK` | `no_fallback_while_passing` | `true` | ⚠️ **到達不能。一度も効いていない**（下記） |
| `MPPI_STEER_GAIN` | `steer_realize_gain` | 0.844085 | = 0.515 × 1.639。MPC には無い |
| `MPPI_STEER_TAU` | `steer_tau` | 0.25 | 同上 |
| `MPPI_RAMPED_MIN_GAP` | `ramped_min_gap_m` | **0.0（OFF）** | ⚠️ **到達不能。効かない**（下記） |
| `MPPI_SIDE_SWAP_RESPECTS_RIVAL` | `side_swap_respects_rival` | **false** | grid A/B で不採用 |
| `MPPI_OVERLAP_HOLD` | `overlap_hold_m` | **0.0（OFF）** | A/B 16本で判定不能・**不採用**（下記） |

### 着手・追い越しの判断（2026-08-27 現在）

**⭕ 生きている（出荷中・T3 = `578101e`）**

| env | パラメータ | 既定 | 何をするか |
|---|---|---|---|
| `MPPI_PASS_GATE` | `pass_gate_need` | **2.50** | 相対速度長 L の間 2.50m を保てる側があるときだけ着手 |
| `MPPI_COMMIT_REL_MIN` | `commit_rel_min_mps` | **2.0** | ★T3。走行中の相手に**少ししか速くないなら着手しない** |
| `MPPI_COMMIT_RIVAL_MIN` | `commit_rival_min_mps` | **5.5** | ★T3。**遅い相手は対象外**（これが無いと遅い車の後ろで止まる） |
| `MPPI_COMMIT_REL_SEC` / `_HYST` | `commit_rel_sec` / `_hyst` | 1.0 / 0.3 | 判定の持続とヒステリシス |
| `MPPI_HOLD_SHADOW` | `pass_gate_hold_shadow` | **true** | **影**（畳むはずだった場所を記録するだけ・指令は変えない） |

**❌ 閉じた（既定 OFF のまま。根拠は `docs/retrospective_20260824-27.md` §3・`docs/spec/surrogate-bench.md` §5/§7）**

| env | 既定 | 閉じた日 | 再開条件 |
|---|---|---|---|
| `MPPI_PASS_GATE_HOLD`（＋`HOLD_COOLDOWN`/`HOLD_REL*`/`HOLD_RIVAL_MIN`） | `false` | 08-27 | クラウドの影で **★失点 > 空振り** になったら |
| `MPPI_HOLD_NEAR` | 0.0 | 08-27 | — （完走率が落ちた） |
| `MPPI_COMMIT_BAN` | `''` | 08-27 | — （着手は帯の 20-170m 手前で下される） |
| `MPPI_HOLD_BAN` | `''` | 08-27 | — （陽性対照は通ったが壁が減らない） |
| `MPPI_CLEARANCE_WIDE` | 0.0 | 08-27 | **罰の重みが変わったら**（接触と壁を 1:1 で交換するため） |
| `MPPI_GATE_LATCH` | 0.0 | 08-27 | 事前登録④（重なり秒）の代わりの指標ができたら |
| `MPPI_PASS_LEN_MIN` | 8.0 | 08-27 | — （15 は狙いの着手を拒否しない・窓は m 単位で不安定） |
| `MPPI_STOPPED_GAP` | 0.0 | — | ⚠️ **判定不能**（bench で 0 発火）。効果なしではない |

⚠️ **上の「閉じた」は全部 `docs/` に根拠がある。** 未対応項目として再着手する前に、
**なぜ当時の否定が当てはまらないのか**を先に書くこと（書けなければ 9 版目）。

---

コスト側（`core/mppi.py`）: `w_cte = 150.0` / `w_bound = 400.0` /
`w_obs = 30000.0` / `bound_floor = 0.30` / `horizon = 33` × `rollout_dt = 0.08`
（= 2.64秒） / `a_max = 1.5`。`rollout_a_max` は**コア既定 0.0・ノード既定 0.50**。

⚠️ `w_cte` は**コア既定 3.0・ノード既定 150.0** と桁が違い、最適な `w_obs` が
10000 と 30000 に割れる。**単体試験と実走で違う設定を測っていないか必ず確認する。**

---

## 既知の欠陥

### 1. 並走中の相手が戦術層から見えない（**閉じた・2026-08-27**。以下は当時の記録）

> **状態（08-27）: 本丸ではなくなった。対応しない。**
> - 能動版（相手を半平面の境界にする `MPPI_RIVAL_BOUND`・「相手を空ける側へ目標を書く」そのもの）を 08-25 に v1/v2 で試し**不採用**。真横の膠着の 60-90% は接触罰帯（中心間 1.30-1.48）＝「見えない」ではなく**物理的に並べない**。楕円系 4 連敗で路線を閉じた。
> - 現行 T3 の実測（run90/91/92）: **膠着秒 1.0 / 2.0 / 4.3 秒/レース**・真横 <1.30 m は 0.0-0.3 秒・主1（並走に入って 10 秒の進行）71.3 / 66.6 / 71.0 m ＝ 満速 6.9 なら 69 m。**並走中はほぼ満速で走っている**。run45 の「15.6 秒＝2.5 秒/周」は現行には存在しない（着手を減らした T3 と側入替の T2 で並走そのものが短く速くなった）。
> - `overlap_hold` の A/B をやり直すなら分母は `overlap_hold_eff_sec`（有効秒）— ただし縛っている場面が消えているので結論は動かない。
> - **再開条件**: 膠着秒が 10 秒台の本が出たとき（`cloud_verdict` の膠着秒・主1・真横秒で見る）。


`_find_lead` が `ds <= 0` を除外するため、相手が並走・後方に入った瞬間に
`lead` が消える。すると `lead is None` の枝で **`FREE` へ落ち
`_target_offset = 0.0`＝「線へ戻れ」を指令**する。ところが線の上には相手が居るので、
`w_obs` の下で最小コスト解が**停止**になる。

実測（クラウド run45・t=234s、s=156→171、**15.6秒・最低 0.15 m/s**）:

```
 t    自車s   v     e_y   左壁  |  d3 e_y    Δs     中心間
232  144.4  5.32  +0.73  3.30  |  -0.39   +10.9   11.18
236  157.3  0.84  +2.11  0.95  |  +0.56     0.0    1.71  完全に並走
238  158.3  0.41  +2.01  1.05  |  +0.62    -1.0    1.78  もう前に出ている
246  161.2  0.73  +0.73  2.20  |  +0.51    -2.8    2.36  相手が落ちて解放
```

**t=238 で既に抜けている**のに8秒間 0.3-0.4 m/s で這った。壁には当たっていない
（0.95m ＝ 車体で0.30m空き）。停止中の `[mppi]` 行は全区間
`FREE lead=なし cap=∞ off=+0.00/+0.00` ＝ **戦術層は cap を掛けていない**。

**この1件だけで 2.5秒/周**。run45 の定常 v<4（3.1）の内訳は
前に相手 0.4 / 罰速帯 0.1 / **その他 2.5 ＝ この1件**。
除けば v<4 は 4.5→2.0 で上位（shibuya 1.9）と並ぶ。

処置は `overlap_hold_m`（**既定OFF・不採用**）。並走を検出したら `_target_offset` を
書き換えず現在の寄せを保持する。

### ⚠️ A/B の結果（2026-08-24・ローカル16本 ABBA・全本 30.0Hz/6周）

| | BASE | HOLD3 (=3.0m) | 差 |
|---|---|---|---|
| 主指標 **v<4 秒/周** | 13.1 | 11.9 | **-1.2**（改善4/8ペア・95%CI [-5.8,+3.4]） |
| crash 罰秒 | 6.5 | 5.6 | -0.9 |
| wall 罰秒 | 47.1 | 25.0 | -18.1 |
| 総秒 | 346.4 | 337.7 | -8.7 |

**符号が揃わないので判定不能**（差なしではない）。ペア差の sd は 7.2 で、
期待した 2.5秒/周 を検出するには **65ペア＝130本＝23時間**要る。

そして**機構の位置で測っても効果が出ない**。並走に**入った瞬間**を標本に取り
（処置は並走の長さ自体を変えるので、並走中の平均速度で比べるとコライダーになる）、
その後**10秒の進行距離**を比べた（n=108）:

    BASE 43.7m ／ HOLD3 44.4m ／ 差 +0.73m  95%CI [-7.4,+8.9]  並べ替え p=0.859

**★ 効かない理由（診断17標本のうち10）: 保持した目標が `off=+0.00/+0.00`。**
この枝は `_target_offset` を**書き換えないだけ**なので、目標が既に 0.0 なら
「0 を保つ」＝ BASE とまったく同じ指令＝**無処置**。相手が後ろから ±3m の窓へ
入ってくる場合（既に線上に戻っている）が該当する。
＝ **発火秒（1本あたり8-44秒）のうち、実際に指令が変わるのは4割程度**。

`overlap_hold_eff_sec`（目標が非ゼロの間だけ積算＝**有効秒**）を solve 行に出すようにした。
次に測るときは**発火秒でなく有効秒**を被覆率の分母にすること。

⚠️ 保持するのは**既に自車が物理的に占有している位置**なので、新たに壁へ寄せることはない。

### 1b. ⚠️ `MPPI_RAMPED_MIN_GAP` は**到達不能なつまみ**（2026-08-24・ピアが発見・こちらでコード確認）

`ramped_min_gap_m` は env → param → `TacticsConfig` と**正しく配線されている**が、
それを使う枝（`race_tactics.py:428`）は外側の

```python
race_tactics.py:405
if cfg.overtake_acc_until_clear and lead is not None and not (abort or done):
```

に丸ごと包まれている。そして `overtake_acc_until_clear` は

* `TacticsConfig` の既定 **False**（`race_tactics.py:126`）
* `mppi_controller.py` は `TacticsConfig(...)` に**渡していない**
* `mpc.launch.xml` に param 行が**無い** ／ `docker-compose.yml` に env が**無い**
* 代入しているのは `scripts/mppi_overtake_iso.py`（isolated 試験）**だけ**

＝ 提出構成では恒久的に False。**`MPPI_RAMPED_MIN_GAP` を何に設定しても cap は inf のまま、
指令は1ビットも変わらない。**

⚠️ `overtake_acc_until_clear` 自体は **2026-08-13 に isolated で否決済み**
（旧14m: ACC無し 174.3m 対 ACC維持 171.8m。2x2 で両方の主効果が負・交互作用なし）。
＝ P2 は「env だけ」では回せず、**否決済みの旗を戻す＋下限の無い枝を足す**ことになるので
設計から見直しが要る。⚠️ `no_fallback_while_passing` の下限は**第1の枝にしか掛かっていない**
ので、`ramped_min_gap_m` の枝では `cap < 相手速度`＝**下がる**（否決された挙動そのもの）。

### 1c. 🚨 `MPPI_NO_FALLBACK` も同じ枝の中で死んでいる（2026-08-24）

`no_fallback_while_passing` の**使用箇所は `race_tactics.py:426` の1箇所だけ**で、それは
405行の `if cfg.overtake_acc_until_clear` の**中**。＝ compose 既定が `true` なのに
**実走行で一度も効いたことがない**。既定が true なので「効いている」と読めてしまうぶん、
`MPPI_RAMPED_MIN_GAP` より危険。

⚠️ **過去のリリースの帰属を訂正する。** `4848ec2 release: FAST を有効化（曲率ゲート開放 +
追い越し中に下がらない）` は2つを束ねていた:

| 束ねた変更 | 到達 | 効果 |
|---|---|---|
| `kappa_max/hard` 0.06/0.13 → **0.13/0.20** | ✅ 到達可能 | **これが全部** |
| `no_fallback_while_passing` False → **True** | ❌ 死んだ枝の中 | **ゼロ** |

＝ FAST の A/B（v<4 30.4→13.9・crash/曝露 104.6→33.4）は**全額が曲率ゲート**であり、
「追い越し中に下がらない」は**一度も実行されていない**。K28（0.20/0.28）が同じ梃子の続きなのは
偶然ではなく、**曲率だけが効いていた**ということ。

### 1d. `side_hysteresis_m` は env も param も無い（到達不能・要コード変更）

`race_tactics.py:113` の既定 0.0 で、`declare_parameter` も launch param も env も無い。
コメントは「採るなら isolated で測ってから」とあるが、**その A/B はコード変更なしには組めない**。
いま困ってはいないが、誰かが `MPPI_SIDE_HYSTERESIS=0.5` と打って「効かない」と結論する経路が残る。

### 到達可能を確認したもの（2026-08-24・ピアが15個を全掃）

ソルバ側 `MPPI_AY_MAX` / `BOUND_CLEAR` / `W_PROG` / `STEER_GAIN` / `STEER_TAU` / `STEER_RATE_MAX`
は `MPPIConfig(...)` へ直接渡され旗に包まれていない。戦術側 `OVERLAP_HOLD` / `OVERLAP_PROBE` /
`OVERLAP_ACTIVE` / `SIDE_SWAP_RESPECTS_RIVAL` / `LANE_PICK_M` / `KAPPA_MAX` / `KAPPA_HARD` も
`update()` の主経路。⚠️ `TacticsConfig` は **37フィールド中 controller が渡すのは15**で、
残り22は既定に固定。うち枝を塞いでいるのは `overtake_acc_until_clear` と `side_hysteresis_m` の2つ。

### 2. 側の入れ替えが相手の居る側へ上書きする（機構は実在・処置は不採用）

`_side_room` が走路境界しか見ないため、相手が幾何的に広い側に居ると
`if other > room + 0.5` がそちらへ寄せ直す。

クラウドのグリッド（複数走行で完全に同一）:

```
自車 e_y = -0.12（線上）  左壁 2.45m / 右壁 4.75m
d3   e_y = -0.31  Δs = +4.0m   ← 真正面
d2   e_y = -3.54  Δs = +1.0m   ← 右 3.4m
```

左 1.60 対 右 3.90 で入れ替えが成立し、`stalk_offset` で d2 側へ寄せる →
**中心間 1.30m（半幅 0.65×2 ちょうど）＝真横で接触** → 罰速度 1.39 m/s に
10〜16秒張り付く。

処置 `side_swap_respects_rival` は実装済み・**既定 false で不採用**。
理由は効果が無かったからではなく、**検証できないから**（後述の
「ローカルのグリッドは良い枝しか引かない」を参照）。

### 3. 継ぎ目の曲率スパイク（修正済み）

`mppi_controller.py` の曲率計算が `np.diff(..., append=x[0])` で巡回を作るため、
継ぎ目の1区間（`ds = 0.085m`）で `kappa = 20.332` を返していた。
スタート/フィニッシュ線の前後12m で追い越しが恒久的に禁止されていた。

### 4. 舵をゲインで割って出していた（修正済み）

規約は `× gain`（PP / MPC）なのに MPPI と `stuck_recovery` は `/ gain` で、
計画の 31% しか実現していなかった。単体試験で出なかったのは iso harness に
ゲインの往復が無いため。

---

## 追わなくてよいと確認済みのもの

判断のたびに再検討しないよう、根拠つきで残す。

### 速度・加速度は上位と同等（`a_max` を上げても意味が無い）

2026-08-23 のクラウド6本（shibuya / 素MPC / RL / MPC / stuck持ち / 自分）:

| | 先頭時の平均v | 非先頭の平均v | 実測 dv/dt p99 |
|---|---|---|---|
| shibuya（上位） | 6.86 | 6.52 | 2.291 |
| **自分（run45）** | 6.81 | **6.60** | **2.367** |

**ペースも加速度も負けていない。** 指令の `acceleration` 欄は自分 1.500 /
shibuya 2.000 の定数だが、**両者とも実測がそれを超えている＝プラントの
拘束条件ではない**。減速からの復帰（4.0→6.5 m/s の所要秒）も
自分 3.85 / 素MPC 3.59 / MPC48 3.64 / RL 4.13 で中位。

⚠️ 上位で唯一ペースが本物に速いのは `rl_raceline_controller_node`（学習済み）の
チームだが、**先頭率 32.5%** という交絡がある（先頭に立つと速度ハンディを受ける）。
先頭率が近いのは shibuya 70.3% 対 自分 74.8% だけで、**そこでの差は全額 v<4**。

### ⚠️ `ay_max`: 16 は否決・**15 は判定不能**（再開の余地あり・2026-08-27 追記）

出典 `docs/plan_3weeks.md:5030-5044`（2026-08-23 未明・**単独走行（清走）・各2本**）:

    11.5（現行）  総秒 282.6/294.3  平均 288.5
    15.0          総秒 280.6/335.6  平均 308.1  隅p10 **1.39**  <0.15m **0.0%**
    16.0          総秒 370.9/289.3  平均 330.1  隅p10 **1.17**  <0.15m **5.6%**

**16.0 は否決のまま。** 隅p10 が 1.39→1.17、<0.15m が 0.0→5.6% で、これは総秒と違い
**毎tickの分布**なので n=2 でも読める。利用者の方針（安定＞速さ）に直接あたる。

**15.0 は「否決」ではなく判定不能。** 腕内の 2本が 280.6 と 335.6 で **55秒**離れており、
1本対1本で読める下限 **41.5秒**（[[build_20260824_is_best_measured_not_degraded]]）を超える。
腕間の平均差 19.6秒はそれより小さい。しかも **15.0 の最良 280.6 は 11.5 の両方より速く**、
安全副指標に代償が無い。原文自身が「`ay_max` そのものの否決ではなく『この形では改善しない』まで」
と書いている。⚠️ **08-23 の走行ログは残っていない**（アーカイブは 08-24 起点）ので、
335.6 が楔だったのかは後追いできない＝この否決は補強できず、測り直すしかない。

**再開を正当化する新情報（2026-08-27・[[rival93_is_faster_in_corners]]）**:

1. 相手 run93 は同じヘアピンで **ay 17.9-20.3**。車両側の天井ではない（我々は 12.9-13.5）。
2. 我々は**既に `ay_max` を超えて走っている**（11.5 の 112-117%）。
   ＝ `ay_max` は拘束ではなく `v_target_ref` を決めているだけ（`core/mppi.py:317`）。
3. 機構: `core/mppi.py:460` の `cost += w_speed * (V - v_tgt)**2` は**両側二次**。
   ヘアピンでは V=8.0 > v_tgt=7.35 なので**速度項はいま減速方向に効いており**、
   `w_prog * ds` が押し返す釣り合いに座っている。`ay_max` を上げるのは「許す」のではなく
   **釣り合い点を上げる**操作。

**測り直すならこの線**（走らせる前に事前登録すること）:

- **15.0 のみ**。16.0 は閉じたまま。
- **n≥4/腕**。n=2 では 41.5秒の床に負ける＝08-23 の敗因そのもの。
- **主指標を総秒にしない**（1件で平均が動く）。**清走ラップの中央値**かヘアピン v を主に。
- **拒否条件を事前登録**: 隅p10 < 1.30 または <0.15m > 1.0% なら、速くても不採用。

⚠️ 留保: 既に v_target を上回っているので、目標を上げても釣り合いが動かない可能性はある。
等価な代替は `w_speed` を下げることだが、そちらは**全周**に効く。`ay_max` は曲率経由なので
**コーナーだけ**に効く分こちらが狙って撃てる。

### 脱出は「入ってから」を改善しても戻らない（**閉じた・2026-08-27**）

クラウド 10 本の脱出 30 件を台帳にした結果、**復帰させているのは脱出ではなく解除後の通常制御**
（全件「後退 3-5m → 前進相 0.0-0.3m の空振り → 解除後に自力で復帰」）。
＝ **脱出を長くする変更は復帰を遅らせるだけ**。既に実装済みの
`ESCAPE_FWD_LAUNCH_MAX_SEC`（前進相を「前へ出てから」数える・`core/escape_executor.py:124`）は
**2026-08-11 に否決**されており、**既定 0.0 のまま**。

**再開条件**: 「**前進相が 1.0m 動けば、解除を待たずに復帰する**」を先に示すこと。
示せない限り、待ちを足すのは純粋な遅延。

「**入らない**」側は T3 で進んでおり（脱出占拠率が版ごとに下がっている）、**追加の余地は小さい**。
⚠️ 脱出の**回数**は比較指標に使えない（同一挙動でも 1 本 5〜37 回）。**占拠率（秒）**で見ること。
根拠: `docs/retrospective_20260824-27.md` §1 の「脱出の占拠率」・`docs/spec/surrogate-bench.md` §5。

### `track_bound_clearance` は束縛条件になっていない

走行中の横位置が有効境界（`ub - 0.85`）から 0.1m 以内に居る割合:

| 自45 | 自44 | shibuya | 素MPC | RL |
|---|---|---|---|---|
| **5.0%** | 10.5% | 30.0% | 6.8% | 13.1% |

**自分は自分の境界に 95% 触れていない**ので、ここを下げても動くのは 5% だけ。
上位の p10 クリアランスが小さい（shibuya 0.54m 対 自分 1.30m）のは
**交通の中で幅を使い切っている結果**であって、境界定数の違いではない。
**p10 は結果指標であって梃子ではない。**

### 速度指令が「実速度 + 0.15 m/s」になっている（実害なし）

`mppi_controller.py`:

```python
msg.longitudinal.speed = float(max(0.0, state[3] + accel * 0.1))
```

`accel` は `a_max = 1.5` に飽和するので、実測は **p10 も p50 も p90 も一律
+0.15 m/s**、実速度との相関 r = 0.995。速度目標ではなく1tick先の予測値を
publish している。shibuya は +4.23（r = 0.507）で本物の目標を出している。

⚠️ **ただし観測可能な不利が無い**（上の復帰時間・実測加速度の両方で中位以上）。
プラントが速度追従ではないためと思われる。**A/B の対象にしないこと。**
