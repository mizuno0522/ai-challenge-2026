# 文献メモ: 多車ヘッドツーヘッドの計画（2026-09-03・P1 の読み外しを受けて）

**なぜ集めたか**: 「機構を直せば結果が付く」を 3 回外した（§30.6）。外した読みは 3 つとも
**相互作用と幾何の扱い**に根がある。この領域の定石を確認し、盗める設計を洗う。

## 我々の外した読みと、文献の定石の対応

### 外し 1: 相手を「等速で動く点」として扱った
P4 の左掃引（線への復帰）は、我々の戦術層には「予測不能な接近」に見えたが、
**相手も参照線へ戻るという運動モデル**があれば 100% 予測できた動きだった。
- **ForzaETH Race Stack**（F1TENTH 実機のヘッドツーヘッド完全スタック）は、相手が見えない間も
  「**レーシングラインベースの運動モデル**」で予測を継続する（EKF 追跡・位置 RMSE 0.17 m）。
  [arXiv:2403.11784](https://arxiv.org/html/2403.11784v2)
- 予測を自分の行動で条件付ける系（**ego-conditioned prediction**）: [IANN-MPPI](https://arxiv.org/html/2507.11940)・
  [Active Interaction-Aware MPPI](https://arxiv.org/abs/2608.21400)。MPPI のサンプルごとに相手の反応を予測する。
- **盗めるもの（最小・数時間）**: 戦術層の相手予測を「等速」から
  「**横は参照線へ収束（観測した横速度で減衰）・縦は等速**」へ差し替える。①②のような
  介入つまみではなく**予測の改善**なので、挙動への副作用が小さい。

### 外し 2: 相互作用を単発の反応（自分だけが動く）で設計した
- ゲーム理論系: 相手が自分に**反応する**前提で合同空間の均衡を探すと、ブロック・ナッジ・
  牽制が**創発**する。[Spica ら（2 人ドローンレース・RSS18）](https://web.stanford.edu/~schwager/MyPapers/SpicaEtAlRSS18DroneRacing.pdf)・
  [Wang ら（多ロボット・sensitivity 付き IBR）](https://msl.stanford.edu/papers/wang_game_2020.pdf)・
  [α-RACER](https://arxiv.org/pdf/2412.08855)・[BR-MPPI ほか MPPI 系の総説](https://www.emergentmind.com/topics/model-predictive-path-integral-mppi)。
  Liniger 系の実測: ゲーム的にするとブロックが出る一方**接触リスクは上がる**。
- **示唆**: 16 日で IBR を積むのは非現実的。ただし定性的な教訓
  「**side（ホモトピー類）は毎 tick 決め直さず、ギャップの位相で選んで保持**」は
  [位相ギャップ同定の MPC](https://arxiv.org/pdf/2603.09188) と我々の側反転事故
  （[[side_swap_overrides_onto_rival]]）が同じ話をしている。
- **決勝規則との接続**: 「特定条件下のブロック禁止」（9/3 発表予定）は
  [Regulation-Aware Game-Theoretic Motion Planning](https://arxiv.org/abs/2508.20203) が
  規則を制約として計画に入れる形の直近例。規則詳細が出たら照合する。

### 外し 3: 壁の原因を交通に帰属した（実際は幾何）
- 定石: **走行線の生成段階で車幅＋安全距離を制約に入れる**。
  [Heilmeier ら（最小曲率 QP・TUM）](https://www.tandfonline.com/doi/full/10.1080/00423114.2019.1631455)・
  [実装](https://github.com/TUMFTM/global_racetrajectory_optimization)・
  [曲率と距離の同時最適化（2025）](https://www.nature.com/articles/s41598-025-21211-2)。
- 我々の線は s=30-60 で**左壁まで 2.2 m**（車半幅 0.65+追従誤差を引くと余裕 ~1.4 m）。
  発進 4 台の密度ではこれが 0-15 秒の壁 15-18 件/24 レースを生む（§30.6・交通を消しても不変）。
- **盗めるもの**: 1 周目（または全周）の線を **s=30-60 だけ右へ 0.5-1.0 m** 寄せた変種を
  raceline 側で作って A/B。つまみでなく**線のデータ**の変更なので副作用が読みやすい。

## その他の実戦スタック（設計の相場観）
- [FSDP: データ駆動の追い越し軌道（2025）](https://arxiv.org/html/2503.06075) — Predictive Spliner 比で成功率 +8.9%。
- [RaceMOP: マップレス多車オンライン計画](https://arxiv.org/abs/2403.07129)
- [Hierarchical Control for Head-to-Head（2022）](https://arxiv.org/pdf/2202.12861)
- [A2RL 実車ヘッドツーヘッド（2026・優勝チーム）](https://arxiv.org/pdf/2602.08571) — 本文未読・PDF 要精読
- [RL による対話的追い越し（TUM 2024）](https://arxiv.org/pdf/2404.10658)
- [Betz ら 総説（2022）](https://arxiv.org/pdf/2202.07008)・[RoboRacer/F1TENTH 総説（2025）](https://arxiv.org/html/2506.15899v1)

## 結論（計画への反映）
1. **予測の差し替え**（相手＝線へ戻る）を P1 の残タスクとして 1 回だけ試す価値あり（介入でなく認知の修正）。
2. **線の右寄せ（s=30-60）**が §30.6 の「幾何が主因」と文献の定石（幅制約つき raceline）の交点＝**本命**。
3. ブロック禁止の規則詳細が出たら 2508.20203 の枠組みで読み直す。

## 公式ドキュメントサイトの追加調査（2026-09-03 朝・ai.html の確認から派生）

- **`ai.html`（AI 講座）は End to End 部門向け**。5 モデル（TinyLidarNet/PilotNet/SAC/VLM/VAD）は
  すべて**カメラか LiDAR が入力**で、S2R 部門の決勝は両方とも使用不可（許可センサ外・`--lidar off --camera off`）。
  → **直接のヒントなし**。唯一の思想的な収穫: [TinyLidarNet](https://arxiv.org/abs/2410.07447) の
  「**静的障害物のみの学習で他車の追い越しに汎化**」＝相手を特別扱いしない単純路線でも成立する傍証
  （ゲーム理論路線の逆側の証言。§30.6 の「介入より認知/幾何」とも整合）。
- **`specifications/interface.html`** — ★9/13 の /awsim 削除スイッチ設計に直結:
  - `/awsim/status`（7 要素: sessionTime/lapCount/thisLapTime/section/timeScale/**boostRemaining/isBoosting**）・
    `/awsim/cmd`（boostCommand 1.0 で発動・再発動は 0.0 に戻してから）・`/awsim/state`
    （Spawned→Grounded→Ready→**Start**→Finish）は**3 つとも SIM 専用と明記**。
  - **実機のみ**: `/vehicle/status/actuation_status`（AWSIM では出ない）
    → stuck_recovery の武装（開始検知）の**実機側の代替ソース候補**。
- **`competition/kart-finals.html`（実機決勝）は WIP** — 「記載内容はすべて暫定」。
  今夜のアナウンス 3 点（AWSIM 更新・ブロック禁止・順位基準）の着地先候補。**watch 対象**。
- `development/development-ideas.html` は初心者向け（制御切替・PP チューニング・stuck_recovery 紹介）。
  既知の内容だが、**岐阜大チーム製 Trajectory Editor**（lanelet2/線の編集ツール・
  `simple_trajectory_generator/data` へ出力）の存在は **s=30-60 右寄せ案**の作業で使える可能性。
