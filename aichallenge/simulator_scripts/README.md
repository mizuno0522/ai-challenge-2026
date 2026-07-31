# simulator_scripts

モード別の AWSIM 起動スクリプト。**起動引数の正本は各 `<mode>.sh`**。

## 呼び出しの仕組み

```
make simulator-<mode> / make dev / make dev2..dev4 / make gate1..gate3
  → docker compose up simulator (SIM_MODE=<mode>)
    → run_simulator.bash <mode> [args...]
      → simulator_scripts/<mode>.sh [args...]

make eval → run_evaluation.bash → evaluation.launch.xml
  → run_simulator.bash <sim_mode>（既定 eval、SIM_MODE で上書き可）
```

- `run_simulator.bash` はモード名（第1引数 > `SIM_MODE` > 既定 `simulator`）で `<mode>.sh` に委譲する。
- モード名 `dev<N>` / `gate<N>` は `dev.sh N` / `gate.sh N` に解決される
  （例: `SIM_MODE=dev2` → `dev.sh 2`）。
- 不明なモードはフォールバックせず、対応モード一覧を出して exit 1。
- Makefile は `*.sh` を wildcard で拾って `make simulator-<mode>` を自動生成する。
  `dev2..dev4` / `gate1..gate3` のエイリアスも `SIM_MODES` に追加してあり、
  `make simulator-dev2` / `make simulator-gate1` のように使える（AWSIM のみ起動）。
- `make dev` / `make gate1..gate3` は AWSIM に加えて Autoware も起動する複合ターゲット。
  `make dev2..dev4` は N 台分の autoware を別 compose プロジェクト（ROS_DOMAIN_ID=1..N）で起動する。

## モード一覧

| スクリプト | 用途 | 引数 | 主な設定 |
|---|---|---|---|
| `qualify.sh` | **クラウド予選の再現** | 車両数 N（既定 3） | 3台 / 6 laps / 600s / sync開始 / collisions・handicap・wall-recovery・ranking **すべて on**（＝AWSIM の既定） |
| `eval.sh` | 単独ラップタイム評価 | - | 1台 / 6 laps / 600s / sync開始 / handicap・wall-recovery・ranking off |
| `dev.sh` | 開発 | 車両数 N（既定 1） | unlimited laps・timeout / count開始 / handicap・wall-recovery・ranking off |
| `parallel.sh` | 複数台レース（開発用） | - | 3台 / 6 laps / 600s / sync開始 / collisions・handicap・wall-recovery・ranking on / start-random off |
| `gate.sh` | Safety Gate テスト | テスト番号 1/2/3/all（既定 all） | 1台。all は test1〜3 を順次実行 |
| `sample-scenario.sh` | シナリオ指定起動 | - | `StreamingAssets/Race/official.yaml` を `--scenario` で読み込む |
| `multiplay-server.sh` | Multiplay 専用サーバー | - | `-batchmode -nographics`、port 7777 |
| `multiplay-host.sh` | Multiplay ホスト | - | 127.0.0.1:7777、vehicle-index 1 |
| `multiplay-client.sh` | Multiplay クライアント | - | 127.0.0.1:7777、vehicle-index 1 |
| `simulator.sh`（既定） | 引数なし素起動 | - | 起動時UIで設定を選択 |

### どのモードで測るか

**順位・追い越し・接触を見るときは `qualify.sh` を使うこと。** `eval.sh` は1台走行なので
接触も追い越しも構造的に起こらず、単独ラップタイムの A/B にしか使えない。実際 2026-07-30 に、
手元 `eval` で 40-41s/lap・ペナルティ0 だった同じコードが、クラウド予選では接触4-8回で
2位に終わっている。クラウドとの差は「3台 / `--collisions on` / `--handicap on` /
`--wall-recovery on`」の4点で、`qualify.sh` はそれを AWSIM の既定値どおりに揃えたもの。

- `--handicap on` … 先頭車の加速度上限を下げる。同一走行の実測（クリーンエア・指令a_max張り付き時の
  p95 dv/dt）で 先頭時 0.30-0.51 m/s² / 非先頭時 0.55-0.81 m/s²。
- `--collisions on` … 車車間の当たり判定。off だと接触ペナルティが一切発生しない。
- `--wall-recovery on` … 接触時に速度が **+1.39 m/s (5 km/h) に約10秒固定**されてから解放される。
  1回あたり再加速込みで実測18-40秒の損失（1周43秒）。

- start-mode: `dev.sh` は count（全車接地後にカウントダウン開始、`/admin/awsim/start` 不要）。
  `eval.sh` / `parallel.sh` は sync（`/admin/awsim/start` 待ち。評価では awsim_state_manager が
  自動送信、手動で送るなら `make awsim-request-start`）。
- センサー（camera/LiDAR）は off が既定。GPU 描画への切り替えは各ファイル末尾のコメント参照。
- 引数の完全な仕様は AWSIM リポジトリの `docs/AIChallenge/specs/CLI.md` を参照。

## 設計方針

**あえてモード別 1 ファイルにしている**（config 集約しない）。
1 ファイルで完結し、コピーしてモードを増やせ、`gate` のような差分も素直に書ける。
そのため `dev.sh` と `eval.sh` のようなほぼ同一ファイルもあるが、意図した重複であり DRY 化しない。

新モードは近いものを `cp` して引数を直すだけ（`simulator-<新mode>` が自動で使える）。
末尾の GPU 切り替えコメントは編集対象行の隣に置くガイドなので、共通化せず各ファイルに残す。
