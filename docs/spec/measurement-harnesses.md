# 計測ハーネスと、結果を信じてよい条件

走行の良し悪しを測る手段は4種類ある。どれも「測れるもの」と「測れないもの」が
はっきり分かれていて、間違った harness で取った数字を根拠に判断すると、
実在しない問題を追いかけることになる。過去に何度もそうなっている。

このドキュメントは「どれを使うか」と「その結果を無効にする条件」を書く。
パラメータの意味そのものは `docs/spec/racing-tuning.md`、
車体寸法とマージンの契約は `docs/spec/vehicle-geometry.md` を見ること。

---

## 0. 何を測っても、まず制御周期を見る

**30Hz を割った走行の結果は、パラメータやアルゴリズムの A/B に使ってはいけない。**

1台のPCで複数台ぶんの Autoware と AWSIM を同時に回すと CPU が飽和し、
`mpc_controller` の制御周期が落ちる。指令の中身（操舵の rms も高周波成分も）は
正常なまま更新だけが遅れるので、**ログを読んでも気づけない**。この状態では
8m/s で最悪 0.8秒＝6.4m のあいだ操舵が更新されず、コース全域で壁に当たる。

実測（`/control/command/control_cmd` の publish 間隔）:

| 走行 | 平均 | dt>50ms | 壁ペナルティ |
|---|---|---|---|
| クラウド予選 (1台1マシン) | 39.7 Hz | 1.2% | 前提条件として正常 |
| ローカル eval (1台) | 36.9 Hz | 2.2% | 0 |
| ローカル qualify (3台・rviz有) | 13.6 Hz | 74.1% | 49件 |

つまり「3台で壁に当たる」という観測は、CPU 不足の走行では **ハーネス側の人工物**
であってコードの欠陥ではない。

確認方法:

```
python3 aichallenge/utils/race_report.py output/<run_id>
python3 aichallenge/utils/race_priorities.py output/<run_id>/d1/autoware.log
```

どちらも先頭に「制御周期: 平均 X Hz / 最低 Y Hz」を出し、30Hz を割った区間が
あれば警告する。**実例（2026-08-08）**: 修正の効果を測ろうとした1本が平均35.8Hz・
最低13.7Hz で、3周・v<0.5 が153.6秒という大幅悪化を示した。原因が修正なのか
周期低下なのか切り分けられないため破棄し、取り直したところ 5周・78.4秒だった。

---

## 1. `make eval` — 唯一の公式な A/B

**用途**: 清走のラップタイム、ペナルティ、周回数。提出前の退行確認。

**測れないもの**: レース。1台構成なので他車が存在せず、追い越しも渋滞も
壁衝突（他車起因）も発生しない。

### 使い方の必須手順

1. `./create_submit_file.bash` — eval は **あなたのソースではなく
   `submit/aichallenge_submit.tar.gz` からビルドする**
2. `./docker_build.sh eval --submit submit/aichallenge_submit.tar.gz` —
   `aichallenge_submit/` を触ったら必ずイメージを作り直す（`--no-cache`）
3. `make eval`
4. 結果は `output/<run_id>/d1/result-summary.json` と `d1-result-details.json`

### 罠

- **dev と eval はラップが約5秒/周ちがう**。両者をまたいで比較しないこと。
- **時間帯をまたぐ A/B は信用できない**。同じコードで昼と夜に取った基準が
  ペナルティ 4/3/5 件 対 8/10/8 件になった実測がある。基準と候補を1本ずつ
  **交互に**取ること。
- eval はイメージ内で全パッケージをビルドし直すので、**ローカルの `install/` が
  古くても eval の結果は正しい**。逆にローカルの `make dev` だけが壊れる
  （実例: レースラインのCSVを差し替えて `bt_navigator` しか再ビルドせず、
  `simple_trajectory_generator` が "File does not exist" で落ちて車が動かなかった）。

---

## 2. `replay_rivals.py` — 本番の他車を時刻どおりに再生

**用途**: 実レースの詰まりを1台構成で決定論的に再現する。封鎖判定・追い越し
地点の計画・スタック検知/脱出・車間追従・ブースト許可の **判断** を測る。
これらは全部 V2X の位置だけを入力にしているので、本番と同じ入力が入る。

**測れないもの**: **物理的な接触**。ゴーストは AWSIM 上に実体を持たないので、
こちらが突っ込んでも止められないし、押し返されもしない。
**「止まる判断をしたか」は測れるが「ぶつかったか」は測れない。**

### 使い方

```
# 1) ホストで mcap から他車の位置を抜き出す（rclpy 不要）
python3 aichallenge/utils/replay_rivals.py '~/ダウンロード/rosbag2_autoware(44).mcap' \
    --export output/race44_rivals.npz
cp aichallenge/utils/replay_rivals.py output/

# 2) 1台構成を起動
make dev

# 3) 再生を開始（自車の発進を検知してから記録どおりに流す）
CMD="python3 /output/replay_rivals.py /output/race44_rivals.npz" \
    docker compose run -T --rm --no-deps autoware-command
```

`/admin/awsim/start` を送るときは YAML のクォートが Makefile 経由だと壊れる
ことがある。スクリプトファイル経由が確実:

```
printf '#!/bin/bash\nsource /opt/ros/humble/setup.bash\nexport ROS_DOMAIN_ID=0\nros2 topic pub -1 /admin/awsim/start std_msgs/msg/Bool "{data: true}"\n' > output/start.sh
CMD='bash /output/start.sh' docker compose run -T --rm --no-deps autoware-command
```

### この harness が示した最も重要な事実

**他車に実体が無く、接触も封鎖もできない条件でも、止まっていた時間の約88%が
そのまま再現する**（本番 race44 の v<0.5 が 94.1秒に対し、再生では 82.7秒）。
1周目は 40.6秒で走れているのに 2〜4周目が 116/157/107秒。
つまり損失の大半は相手に塞がれた結果ではなく、こちらの判断が作っている。

### 検証できない領域

相手と密着して `front_vehicle_gap == 0` になる状況（実体が無いのですり抜ける）は
作れない。緊急停止のクリープや gap==0 のガードを測るには、実体のある車を
前で止める `blockade_ctl.py` が要る。

---

## 3. `blockade_ctl.py` — 実体のある車を決定論的に前で止める

**用途**: 前を塞がれた状態を作る。接触・押し合いを含む。

**測れないもの**: 止める位置と時刻はこちらが決めた値であって、本番で起きた
ことではない。本番の再現ではない。

`replay_rivals.py` が作れない「gap==0 の固着」を測れる唯一の手段。

---

## 4. ログと rosbag の事後解析

クラウドの実走ログ（`autoware(NN).log` + `rosbag2_autoware(NN).mcap`）が
唯一の「本物」。ただし解析には決まった罠がある。

### 時刻軸が2つある

ログの絶対時刻と mcap の絶対時刻は**一致しない**し、**長さも違う**。

実測（race46）:

```
log  1786136683.5 .. 1786137250.7  (長さ 567.2s)
mcap 1786136703.5 .. 1786137096.1  (長さ 392.6s)
```

mcap がログより先に終わることがある（記録が途中で止まる）。ログ側の時刻を
mcap 相対に直すときは `mt = t_abs - mcap_start` を使い、範囲外を必ず捨てる。
`t - (mcap_start - log_start)` のように相対時刻へオフセットを足し引きすると
桁が合わずに全件が範囲外になる。

### 自車は V2X に載っていない

`/v2x/vehicle_positions` に入るのは他車（d2, d3）だけ。自車は
`/localization/kinematic_state` から取る。

### `kappa_radpm` 列は絶対値

レースラインCSVの `kappa_radpm` は全点 >= 0 で、**向きの情報が無い**。
イン/アウトの判定やコーナーの左右にこの列を使うと全部「左」になる。
向きが要るときは x,y から符号付き曲率を計算すること
（`aichallenge/utils/course_map.py` の `signed_curvature()`）。

### コーナー番号

`python3 aichallenge/utils/course_map.py` が曲率からコーナーを切り出して
T1..T9 の表と図を出す。s[m] だけで場所を呼ぶと人と共有できない。

---

## 解析スクリプト一覧

`aichallenge/utils/` 配下。

| スクリプト | 何を出すか |
|---|---|
| `race_report.py` | ラップ / ペナルティ内訳 / 制御周期。**最初に見る** |
| `race_priorities.py` | 「止まっていないか」「相手より遅くないか」を秒数で。状態別の時間と速度 |
| `course_map.py` | コーナー番号 T1..T9 の表と図。符号付き曲率 |
| `replay_rivals.py` | 本番の他車を再生（上記2） |
| `blockade_ctl.py` | 前を塞ぐ（上記3） |
| `reopt_line.py` | 区間を限定してレースラインを壁から離す |
| `mpc_kappa.py` | **MPC が実際に見る曲率と v_ref** を ReferencePath と同じ手順で再現 |
| `wall_penalty_report.py` | 壁ペナルティの位置と速度の分類 |
| `overtake_ab_report.py` | 追い越しの合否判定 |
| `pass_count.py` | 順位が入れ替わった回数 |

### `mpc_kappa.py` を使う理由

レースラインCSVの `kappa` 列でも、CSVの350点から幾何的に出した曲率でも、
**MPC が使う値ではない**。ReferencePath は resolution(0.6m) で打ち直し、
smoothing_distance(2) で均し、隣接3点の方位差で曲率を作り直す。
速度は `v_max_dyn = sqrt(ay_max/|kappa|)` で決まるので、ラインを触ったときに
効くのはこの kappa。v_ref を落とさない上限は `kappa = ay_max / v_cap^2`
（現行値なら 18 / 9.6^2 = 0.195）。

⚠️ ここの `v_cap` は **9.6 m/s**＝レースラインCSVの `vx_mps` の上限であって、
`config.yaml` の `v_max: 50.0` ではない。50.0 は別の頭打ちで、実際に効いている
速度上限はCSV側の 9.6。
