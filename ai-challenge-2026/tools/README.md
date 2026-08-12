# tools — レース検証ハーネス

このディレクトリは **ROS パッケージではない**（`COLCON_IGNORE` を置いてある）。
`aichallenge-racingkart` 側のホスト環境で走らせる検証用スクリプトと、その適用パッチ。

中身は 2026-07-31 のクラウド予選敗因調査で作ったもの。**この調査の結論のうち最も重要なのは
「手元のレース結果はほとんどが計測環境の人工物だった」という点**なので、パラメータを触る前に
必ずここを読むこと。

---

## 1. なぜ `make eval` でレースを評価できないか

`eval.sh` は **1台走行**なので、接触も追い越しも構造的に発生しない。単独ラップタイムの
A/B にしか使えない。クラウド予選との差は 4 点あった:

| | ローカル `eval` | クラウド予選 |
|---|---|---|
| 台数 | 1 | 3（`d1`=自車, `d2`/`d3` がライバル） |
| `--collisions` | on | on（`parallel.sh` は **off** になっていた） |
| `--handicap` | **off** | **on**（AWSIM 既定） |
| `--wall-recovery` | **off** | **on**（AWSIM 既定） |

- `--handicap` は「先頭を走っている車の加速度上限を下げる」。同一走行内の実測（クリーンエア・
  指令 a_max 張り付き時の p95 dv/dt）で **先頭時 0.30-0.51 m/s² / 非先頭時 0.55-0.81 m/s²**。
- `--wall-recovery` on だと接触時に速度が **+1.39 m/s (5 km/h) に約10秒固定**されてから解放される。
  1回あたり再加速込みで実測 18-40秒の損失（1周 43秒）。

そのため手元で 40-41s/lap・ペナルティ0 の同じコードが、クラウドでは接触して2位で負けていた。

---

## 2. 【最重要】制御周期を必ず確認する

`/control/command/control_cmd` の実 publish 周期（設定値は 40Hz）:

| 環境 | 周期 | dt>50ms | 壁ペナルティ |
|---|---|---|---|
| クラウド予選（1台1マシン） | 39.7 Hz | 1.2% | — |
| ローカル `eval`（1台） | 36.9 Hz | 2.2% | 0 |
| ローカル `qualify` **2台** | 35.1 Hz | 3% | **0** |
| ローカル `qualify` 3台 | 26.9 Hz | 15% | 7 |
| ローカル `qualify` 3台 + rviz | **13.6 Hz** | 74% | **49** |

12スレッドのPCに Autoware 3台ぶん + AWSIM を載せると CPU が飽和する。13.6Hz・最悪0.8秒停止では
8 m/s で **6.4 m のあいだ操舵が更新されない**。結果、コース全域で壁に当たる。

**厄介なのは指令の中身が正常に見えること。** 単独走行（ペナルティ0）と3台走行（壁49回）で、
操舵の rms・p95・高周波成分・反転頻度はすべて数%以内で一致していた。変わるのは更新間隔だけ
なので、ログを読んでも気づけない。

さらに **26Hz 帯では同一コードでペナルティが 7件と43件に振れた**。走行間のばらつきが
パラメータの効果を完全に埋めるので、**この帯域での A/B はすべて無効**。

→ 走行後は必ず `race_report.py` を実行し、30Hz を割っていたらその結果は捨てること。
このPCでは **最大2台**、かつ `RUN_MODE=awsim-no-viz`。

---

## 3. どのハーネスが何を測れるか

| ハーネス | 台数 | 測れるもの | 制御周期 |
|---|---|---|---|
| `make eval` | 1 | 単独ラップタイムのみ | 36.9 Hz |
| `make qualify CARS=2` | 2（クローン） | 接触・ペナルティ（クラウド条件） | 35 Hz |
| `make qualify CARS=3` | 3（クローン） | **何も測れない（CPU不足）** | 27 Hz |
| `make overtake-ab` | 2（d2を減速） | **追い越しの A/B（唯一機能する）** | 34 Hz |
| `make overtake` / `--npcs` | 1 + NPC | **追い越しを一切測れない** | 37 Hz |

### 罠1: AWSIM の NPC は V2X に載らない

`--npcs 3` で走らせた rosbag の `/v2x/vehicle_positions` は **0件**だった。bt_navigator は
V2X しか見ないので NPC は完全に不可視。自車はただ前を塞がれるだけで、追い越し tick 0回、
ラップ 121s / 293s / 463s になる。

### 罠2: クローン車同士は追い越さない

`qualify CARS=2/3` は同じ MPC を並べるだけなので全車が等速に落ち着き、追いつく状況が
生まれない。実測で d1 は6周とも追い越し tick 0回だった。

### `make overtake-ab` が両方を解決する

実車両を2台（＝両方 V2X に載る）出し、起動後に d2 の `v_max` を実行時に下げる:

```
ros2 param set /mpc_controller v_max 22.0   # ROS_DOMAIN_ID=2 側
```

d2 が 57s/lap の移動障害物、d1 が 42s/lap になり、d1 は毎レース 130-380 回の追い越し tick を
踏む。`RIVAL_VMAX` で相手の速度を変えられる。

---

## 4. 使い方

```bash
# クラウド条件でのレース（接触・ペナルティを見る）
make qualify CARS=2

# 追い越しの A/B
make overtake-ab                  # 既定 RIVAL_VMAX=22.0 km/h

# 走行後は必ず
python3 aichallenge/utils/race_report.py output/<timestamp>
```

`race_report.py` はラップ・ペナルティ内訳（crash/wall/over）・制御周期を出し、
30Hz を割っていたら **exit 1 で「比較に使うな」と明示する**。

---

## 5. ファイル

| ファイル | 置き先 |
|---|---|
| `race_report.py` | `aichallenge/utils/race_report.py` |
| `qualify.sh` | `aichallenge/simulator_scripts/qualify.sh` |
| `racingkart-harness.patch` | `aichallenge-racingkart` リポジトリのルートで `git apply` |

`racingkart-harness.patch` に含まれるもの:

- **Makefile** — `qualify` / `overtake-ab` ターゲット、`CARS` / `NPCS` / `RIVAL_VMAX` 変数
- **run_autoware.bash** — `RECORD_ROSBAG=true` で rosbag 記録を有効化（dev/qualify 経路は
  録っていなかったため、走行後に操舵も速度も他車との位置関係も一切定量化できなかった）
- **run_simulator.bash** — `SIM_MODE="qualify 2"` のようにモード名＋引数を渡せるよう語分割
- **simulator_scripts/parallel.sh** — `--collisions off` → `on`、`--wall-recovery off` → `on`
  （3台走らせながら車車間の当たり判定を切っていたので、接触が一度も再現できなかった）
- **docker-compose.yml** — `RECORD_ROSBAG` をコンテナへ渡す
- **simulator_scripts/README.md** — モード表の更新（`parallel.sh` の記述が実態とズレていた）

適用:

```bash
cd <aichallenge-racingkart>
git apply tools/racingkart-harness.patch
cp tools/race_report.py aichallenge/utils/
cp tools/qualify.sh    aichallenge/simulator_scripts/
chmod +x aichallenge/utils/race_report.py aichallenge/simulator_scripts/qualify.sh
```

---

## 6. 補足: 結果 json の場所

AWSIM の JudgeSystem は `d<N>-result-details.json` と `result-summary.json` を
**カレントディレクトリ**に書く。素の `run_simulator.bash` は cwd を `/aichallenge` のままに
するので、走行のたびに同じファイルが上書きされて走行との対応が取れなくなる。
`qualify.sh` は起動前に `LOG_DIR` へ移動するので、走行ごとに独立して残る。
ペナルティ内訳（`crash` / `wall` / `over`）はここにしか出ない。

`over` は加速度ではなく **pass-zone の速度上下限違反**（AWSIM バイナリの文字列
`speed_violation: speed outside the pass-zone min/max range`）。加速度に対する
ペナルティは存在しない。`1.37 m/s²` は `physics.maxAcceleration` という物理上限。
