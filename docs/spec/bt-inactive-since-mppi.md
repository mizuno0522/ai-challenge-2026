# BT 側の機構の生死一覧（2026-08-25・クラウド構成 CONTROL_STACK=mppi）

境界: **bc8964c / 76a078e（2026-08-22）** で既定の制御器が MPPI 単独になった。
クラウド run30（20260822-135526）以降は全部この構成（ログに `常時 engage（MPPI が唯一の制御器）`）。
それ以前（run29 まで・MPC 時代）は BT の軌道を NMPC が追従していたので、下の「死」は**08-22 以降の話**。

配線の根拠: mppi_controller.py:294-303（BT の購読は `use_bt_tactics` の中だけ）／:707-716（自前 RaceTactics）／
escape_executor.py:224-234（生きているのは escape_command の[方向, 舵]）／boost_supervisor.py:118（boost_permitted を直接購読）。

## 死（BT の軌道・オフセット・速度を経由するもの＝車に届かない）
| 機構 | 出荷/実装 | 08-22 以降 | 備考 |
|---|---|---|---|
| 🛑 EmergencyStop / HARD STOP / 🐌スラック | 07月〜 | **死** | 追突の最終防衛線が MPPI 側に**無い**（MPPI は ACC cap と楕円のみ）。**→ 対応しない（08-27 判定）**: 下の脚注。再開条件は追突型が実車で出たとき |

> ⚠️ **この懸念は、現行データでは実現していない**（2026-08-27 検算）。
> run84/85/86/87/90/91/92 の中心間 <1.9m の接触 **27 件を車体座標で分類 →
> 追突 0・被追突 0・真横 27**（|lat| 1.29-1.80・|along| ≤1.2）。
> 独立にやり直した 8 件（run87/92）も**全部 真横**で、直前 1 秒の Δv は ±
> （「制動ゼロで突っ込む」型は無い）。
> 機構: BT の 🛑 は**離散の最終手段**だったが、MPPI は**楕円の縦半径 2.6m と ACC cap が
> 毎 tick 効く**ので縦の接触が先に消える。残っているのは**横**
> （設計値 `pass_clearance 1.7` の直下・`vehicle-geometry.md`）。
> ＝ `docs/plan_3weeks.md` の「**追突 48%**」は **MPC+BT 時代の台帳**で、現行スタックには当てはまらない。
> ⚠️ ただしこれは **7 レースで観測されなかった**というだけ。決勝の 4 台など交通の密度が変われば再発しうる。
> **実車で追突型が 1 件でも出たら、この判断をやり直すこと。**
| 🤝 横に出切るまで詰めない（speed_cap） | 07-31 | **死** | |
| FollowVehicle ACC（target_gap 15 / hold_gap 6 / open_rate） | 08-07〜09 | **死** | MPPI 側は min_gap 3.0 + 0.45v |
| ExecuteOvertake の着手ゲート（need_room / 分離 1.20 / 🪫緩和 / 直線条件） | 07月〜 | **死** | |
| **禁止帯 overtake_forbid_s [235,295]** | 568433dc 08-19 | **死** | s=277 の罠を守るものが無い。run56/58 の停滞地点 s≈244-251 |
| 🅿️ 両者停止ゲート（both_stopped / forbid_revive） | 8464a140 08-20 | **死** | 出荷時の eval も単独走行で 0 発火＝一度も測れていない |
| contact_zero（接触域で床 0） | 568433dc 08-19 | **死** | |
| min_cruise 床（apply_min_cruise_speed） | 07月〜 | **死** | 「床が緊急停止を上書き」系の memory は MPC 時代のみ有効 |
| collision_guard | — | **死**（config でも無効） | 二重に死 |
| 🧹 掃引ガード（オフセット削減） | 08-20 | **死** | |
| ↩️ 戻り切れる分だけ許す（corridor_retreat） | a6af60b5 08-20 | **死** | |
| コリドークランプ / 成形（shape_offset_by_corridor） | 08月 | **死** | corridor_t48.csv は BT だけが読む。MPPI は占有格子から自前で幅を測る |
| low_speed_corner_target（低速でコーナー外へ） | 08-06 | **死**（config でも 0） | |
| 🏁 start_dash（側・振幅・保持箱 ③④） | 08-10 / 08-25 | **死** | 実現した -1.9〜-4.2m は MPPI 自前の stalk(0.8)+OVERTAKE(2.5) |
| 🏁 スタート窓の封鎖判定無効化 | 08-19 | **死** | |
| IsPathBlocked（封鎖→緊急停止） | 07月〜 | **死** | |
| 🚧 ESCAPE_FWD_GATE（前進の速度を出さない ②） | 08-23 | **死** | executor は ESCAPE_FWD_SPEED=2.0 定数 |
| 🔎 着手見送り / 🟢 追い越し可能 / 📤 出力 のログ行 | — | **影** | 読むな。MPPI の `| FOLLOW/OVERTAKE ... 見送り[...]` 行を読む |

## 生（BT → 車 に届く経路がある）
| 機構 | 経路 | 備考 |
|---|---|---|
| IsStuck（スタック検知・🚧前方に車が居るの抑止 5秒） | escape_command を出す条件 | 生 |
| EscapeManeuverAction の**方向**（REV/FWD）と舵、🧭heading_abort、①🧭×前方空き | escape_command [方向, 舵] | 生。ただし executor が自分の相タイマーで切り替えるので効きは小さい |
| escape_reverse_heading_scale（後退の舵を殺す・1fffd79e） | escape_command の舵 | 生 |
| boost の許可（start_boost_min_gap / ②時機ゲート） | /bt_navigator/boost_permitted → boost_supervisor | 生 |
| 脱出の相タイマー・クールダウン・速度 | **executor 自身の定数**（BT ではない） | 生。直すなら escape_executor.py |

## MPPI 側（全部 生）
race_tactics: pass_clearance 1.7 / min_gap 3.0+0.45v / gap_kp 0.8 / stalk 0.8@18m / trigger 14 / kappa 0.20-0.28 / ot_gain_min 1.2 /
min_speed_floor 1.2 + stalled_lead_floor_skip 1.2 / lane_pick 10 / lane_room_aware / overlap_active 3.0。
mppi.py: w_obs 30000 / r_safe 2.6×1.8 / w_wall 200 / track_bound_clearance 0.85 / w_prog 1.0。

## 読み直しが要る memory（08-22 以降にクラウドで「BT の効果」として読んだもの）
- 禁止帯の効果（hairpin_ban_zone_case / release_gamble_20260819）… MPC 時代の測定は有効、**以後の走行には効いていない**
- release_20260820_stopped_gates（両者停止）… 出荷時から 0 発火、以後は死
- release_20260820_retreat_and_forward_first の ↩️ 側 … 死（脱出前進優先は差し戻し済み）
- sweep_guard_released_but_near_inert … 08-22 以降は「不活性」でなく「不在」
- start_boost_rams / start_window_floor / grid_zero_command … 床と start_dash は死、boost は生
- escape_forward_gate_latches_with_heading_abort … 🚧 側は影。①は方向だけ生
- **今夜自分が書いた 🤝/HARD STOP/🅿️ の発火数** … 影の統計。取り消し済み

## 使い方
- 新しい処置を BT に書く前に: **その値が escape_command か boost_permitted に乗るか**。乗らないなら車に届かない。
- クラウドログを読むときは `[mppi]` の診断行だけを機構として読む。BT の絵文字行は「BT がそう思った」以上の意味を持たない。
