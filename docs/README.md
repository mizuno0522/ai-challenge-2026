# ドキュメント運用方針

## 方針

- `docs/spec/` — 現仕様を記述する spec。コミットして最新を維持する。
- `docs/plan/` — 実装計画（手順 / PR 分割 / TODO）。陳腐化しやすいため **コミットしない**（`.gitignore` 済み）。ローカル管理のみ。耐久性のある設計判断は spec に反映する。
- `docs/interface/` — **インターフェイス契約**（変更すると依存側が壊れる安定面）。spec が「なぜ・どう作ったか」を記述するのに対し、interface は「何を約束し、破ると何が壊れるか」を記述する。コミットして最新を維持する。
- `docs/guide/` — オンボーディング・発表用ガイド・スライド。**ここだけ Marp スライド（`*.marp.md`）を許可**する。
- `docs/spec/architecture.md` — リポジトリ構成・Compose トポロジ・評価フローのテキスト図（画像は使わず ASCII / 表で表現）。
- リファレンスドキュメント（`docs/spec/`・`docs/interface/`）は画像なし・Marp なし・SVG なしの plain Markdown のみ。図は ASCII ツリー / 表で表現する。`docs/guide/` は Marp デッキ（`*.marp.md`）を使用可。
- 命名規約: spec / interface はトピック名・日付なし（例: `compose-overlays.md`、`participant-interface.md`）。

## docs/spec/ 一覧

- `host-uid-containers.md` — 全 dev サービスをホスト UID/GID で実行する設計（rocker 相当を docker compose の `user:` / `HOME=/tmp` / `group_add` で再現）。実装状況・差異（sound.yml は simulator のみ、group_add は数値 GID）も記載。
- `architecture.md` — リポジトリ構成 / Compose トポロジ / ドメイン・Launch 階層 / 評価フローのテキスト図。
- `compose-overlays.md` — `.env` の `COMPOSE_FILE` で GPU / サウンド を切り替えるオーバーレイ設計（複数 compose ファイル構成の正）。
- `docker-audio.md` — Linux（PipeWire / Pulse）で `simulator` コンテナからホストへ音声を出すための前提と手順。
- `how-to-setup.md` — 環境構築（Ubuntu 22.04 想定）。`setup.bash` による対話一括セットアップから起動確認まで。
- `introduction.md` — 初学者向け `make dev` / `make eval` 入門。ホストでコマンドを実行し docker compose で AWSIM と Autoware を動かす全体像。
- `log-design.md` — `/output` 配下へログを集約する設計（compose / `run_evaluation.bash` の出力レイアウト）。
- `makefile-target-naming.md` — Makefile ターゲットの `<service>-<command>` 命名ガイドライン。
- `mpc-integration.md` — `multi_purpose_mpc_ros` のインテグレーション設計（MPC 構成）。
- `mppi-controller.md` — **現行の提出制御器 MPPI** の配線・戦術層（`race_tactics.py`）・パラメータ・既知の欠陥。⚠️ **bt_navigator の判断は MPPI に届かない**ことを最初に確認すること。
- `measurement-harnesses.md` — **主指標 `v<4 秒/周`（発進40秒/定常に分割）と判定の規律**、走行を測る5つの手段（eval / 他車の再生 / 封鎖 / グリッド固定 / 事後解析）と、**結果を無効にする条件**（制御周期30Hz、dev と eval の非互換、時刻軸の罠、ログの標本間隔）。使ってはいけない指標の一覧と解析スクリプト一覧つき。
- `vehicle-geometry.md` — 車体寸法の真値と、層ごとの手置きマージン。コリドーの生成側と利用側が守るべき契約（値がずれると走路幅を捨てる）。
- `racing-line.md` — レースラインの2形式と参照4箇所、差し替え手順と再ビルドの必須範囲、`reopt_line.py` の使い方、現行ライン `t48` の経緯と実測コスト。
- `analysis_20260828_T5_vs_rivals.md`（docs 直下） — **08-28〜30 の判定台帳**: 先頭ハンディ、1 位チーム（CUDA MPPI）との差、T5→T12b の各版の ABBA・eval・クラウド結果、安全ゲート（§15）、ghost ハーネス（§19-21）。閉じた項目は各節に根拠と再開条件を書く。
- `retrospective_20260824-27.md`（docs 直下） — 提出物の推移と版一覧（末尾）。
- `plan_finals_20260919.md`（docs 直下） — **決勝（SIM・9/19）へのブラッシュアップ計画**: 勝ち筋（崩れる本を無くす）・現在地・P0 安全ゲート 3／P1 発進 1 周目／P2 復帰の機構・週次スケジュール・検証の規律・リスク。予選は一般部門 11 位で通過。
- `issue_tree_traffic_loss.md`（docs 直下） — **課題台帳**: 交通中の失点のなぜなぜ分析・MECE のロジックツリー（枝ごとの状態）・**動かしてよい量の物理的な範囲**（半幅 0.650／ヨー p90 0.121・p99 0.269／接触 1.85）・フォロー表・計器の雑音床。**処置を設計する前にここを読む**。⚠️ **§25-27（2026-09-01）が最新**: 決勝は 4 台の土俵（`aichallenge/utils/duel4.sh`）で 106 レース。**つまみ 8 種すべて無効**で、壁の罰の 56% は「止まったまま積算された秒」。§27 に運用の失敗（PID 待ちで 5 時間空転・ディスク 98%）。§25 は: TRIO は実戦 race132 と 3 台デュエル 20 本（4 勝 16 敗）で**取り下げ**。判定は「①勝った本数 → ②秒差 → ③発火」の順に直した。土俵は `scratchpad/duel3.sh`（P1/P2 に版・P3 に這う車・配置入れ替え）。§22-24（08-31）: 幅の門を緩める方向は 4 通りすべて総秒が動かず（時間は保存される）、**門＋カプセル＋壁中断の 3 点セット**で初めて 6 周が縮んだ（ghost 16/16 p=0.0026・3 台 10/10 p=0.0057）。§22.6 に**帰属の計器の穴 2 件**（発進前 32 秒・真横の膠着）。
- `traffic-behavior.md` — 他車が居るときに走る層の構成、実測された欠陥5件とその修正、否決された案、残っている本丸。⚠️ 「ツリーの構成」以降は **MPC / bt_navigator 構成の記録**で、現行の MPPI には届かない。

## docs/guide/ 一覧

- `beginner-deck.marp.md` — リポジトリの構造と基本操作を10分で把握する初学者向け Marp スライド。

## docs/interface/ 一覧

- `participant-interface.md` — 参加者（提出者）が守るべき契約（提出 tar.gz レイアウト / `control_method` / 必須トピック I/O / eval イメージで固定される前提）。
- `evaluation-interface.md` — 評価・システム基盤側が守るべき契約（ドメイン規約 / admin・awsim トピック / ノード責務分離 / 成果物・result JSON スキーマ）。

## 今後の課題（バックログ）— 2026-08-27 に棚卸し・全件クローズ

実装計画（plan; ローカル管理）から引き継いだ 6 件。08-27 に現物（orchestrator / Makefile / compose / utils）を確認し、**実装済み 1・sweep 側で充足 1・対応しない 4** で閉じた。再開条件を満たす事象が出たら、この表の行を開き直す（根拠は file:line）。

| 項目 | 判定 | 根拠（現物） | 再開条件 |
|---|---|---|---|
| readiness タイムアウト（`/admin/awsim/state` 待ち） | **対応しない** | `autostart_orchestrator_node.py:454-464` `_wait_for_vehicle_state` は無期限だが、実際に起きた立ち上がり失敗は `ROS_DOMAIN_ID` 抜けの 1 形態のみで `eval_cloudlike.sh:31` に注記済み。夜間 sweep は runner 側の壁時計上限（`grid_race.sh:80-84` 1200 秒・AWSIM `RACE_TIMEOUT` 600 秒）で有界 | 立ち上がり待ちで 1 本以上を失う事象が再発したとき |
| fail-fast（衝突 N 秒・低速 N 秒で打ち切り） | **対応しない** | 打ち切りは主指標（総秒・v<4・完走率）そのものを変える。`result-summary.json` は AWSIM が書き、スキーマに打ち切り理由の欄が無い（`docs/interface/evaluation-interface.md:173-180`）。上限は `RACE_TIMEOUT` 600 秒で既に有界 | 1 本 600 秒の浪費が sweep の律速になったとき（現状 1 本 ≈330 秒・完走率 5/6 以上） |
| ROS 2 ログ集約（`ROS_LOG_DIR`）＋「最初に見るログ 3 点セット」 | **実装済み** | `run_evaluation.bash:10-14` / `run_autoware.bash:41-43` / `record_all_rosbag.bash:51-53` / `vehicle/run_driver.bash:15-16` が `output/<run_id>/d<N>/ros/log` へ誘導。3 点セットは `docs/spec/log-design.md` 3.1 節に記載（08-27） | — |
| >4 台の並列起動 | **対応しない** | `Makefile:204-213` は 1..4 固定・`evaluation-interface.md:27` も 4 ドメイン。**決勝は 4 台・NPC なし**で要件が無い（`make qualify CARS=N` は起動だけ N に対応） | 5 台以上の走行が要件になったとき（Domain 設計・負荷の再設計が前提） |
| finish→down 自動化 | **sweep 側で充足** | 全 sweep runner が `result-summary.json` の出現で `make down`（`grid_race.sh:80-86`・`campaign3.sh:65`・`replay_ab.sh:64` ほか 11 本）。単発の `make dev/qualify/eval` は「To stop: make down」の案内のみ（`Makefile:76,113,179`）。ノード側 `exit_on_finish` は既定 false（`awsim_state_manager.param.yaml:7-8`） | 単発起動を無人で回す要件が出たとき（`exit_on_finish: true` で足りる見込み） |
| 配布用 rosbag のトピックフィルタ | **対応しない** | レース用 bag は 6 トピックの whitelist 済み（`autostart_orchestrator.param.yaml:17-31`・`_rosbag_argv`）。全トピック bag（`record_all_rosbag.bash:59-66` `-a`）はデバッグ用で配布していない | 全トピック bag を配布する要件が出たとき（`-x` でカメラ除外を足すだけ） |

⚠️ 副産物: `aichallenge/utils/record_rosbag.bash` はレース実行時には使われない死んだ複製（同ファイル 23-30 行に経緯）。「既知の残クリーンアップ」の重複解消と同じ扱い。

## 既知の残クリーンアップ

`repo-cruft-cleanup` 計画の未完了項目（いずれも実在確認済み）。

- `record_rosbag.bash` が `aichallenge/utils/` と `vehicle/` に重複。手動記録ワークフロー（`vehicle/README.md`）が参照するのは `aichallenge/utils/record_rosbag.bash` で、`vehicle/record_rosbag.bash` への参照は見当たらない。どちらを正とするか（重複解消）を要確認。
- `docker-entrypoint.sh` 3 行目のコメントに `for rocker sessions` が残存 → rocker 廃止に合わせた更新が必要。
