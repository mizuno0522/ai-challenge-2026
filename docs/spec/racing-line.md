# レースラインの作り方と差し替え手順

レースラインは4箇所から参照される。1箇所でも取り残すと、車が1周も走らないか、
別の幾何に対してクランプする。この文書は「何を作り、どこを直し、何を確認するか」
を書く。

パラメータの意味は `docs/spec/racing-tuning.md`、
マージンの契約は `docs/spec/vehicle-geometry.md` を見ること。

---

## ファイルの形式

同じ形状を2つの形式で持つ。**両方を更新しないと動かない。**

### `multi_purpose_mpc_ros/env/final_ver3/<name>.csv`

```
s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2
```

MPC が読むのは **x_m と y_m だけ**（`common.py` の `load_ref_path()` は
`wp_x, wp_y, _, _` で受ける）。`ReferencePath` が resolution 0.6m で打ち直し、
smoothing_distance 2 で均し、曲率も速度プロファイルも作り直す。

残りの列の消費者:
- `s_m`, `kappa_radpm` … `boost_supervisor`（`boost_windows_s` の位置合わせ）
- `kappa_radpm` … `course_map.py`（ただし**絶対値**なので向き判定には使えない）

### `simple_trajectory_generator/data/<name>_final_ver3.csv`

```
x, y, z, x_quat, y_quat, z_quat, w_quat, speed
```

`speed` が実際に配られる目標速度になる。**env 側の `vx_mps` と一致させること。**

---

## 差し替えで直す4箇所

| ファイル | 何を書き換えるか |
|---|---|
| `multi_purpose_mpc_ros/config/config.yaml` | `reference_path.csv_path` |
| `aichallenge_submit_launch/launch/reference.launch.xml` | `track_raceline_file`（generator 形式のファイル名） |
| `aichallenge_submit_launch/launch/reference.launch.xml` | `corridor_csv` |
| `multi_purpose_mpc_ros/launch/boost_supervisor.launch.xml` | `trajectory_csv` |

config.yaml の `csv_path` と launch の `base_raceline_file` は
**必ず同じラインを指すこと**。

### 差し替えたら必ず再ビルド

CSV は `install/` へコピーされるので、**CSV を運ぶパッケージも再ビルドする**。
`bt_navigator` だけを再ビルドすると、`simple_trajectory_generator` が

```
ERROR: File does not exist: '.../data/<name>_final_ver3.csv'
process has died [exit code -6]
```

で落ち、`bt_navigator` が「Waiting for Odometry and Base Trajectory」のまま
車が1度も動かない。

```
colcon build --packages-select simple_trajectory_generator multi_purpose_mpc_ros bt_navigator
```

`make eval` はイメージ内で全パッケージをビルドし直すので影響を受けない。
壊れるのはローカルの `make dev` だけ。

---

## `reopt_line.py` — 区間を限定して壁から離す

`aichallenge/utils/reopt_line.py`。指定した弧長の窓だけラインを動かし、
**窓の外は1点も動かさない**。

```
python3 aichallenge/utils/reopt_line.py \
    --floor 2.15 --taper 20 --length 100 \
    --window 160:195 --window 258:305 \
    --out <env>/traj_mincurv_t48.csv
```

`<out>` と `<out>_gen.csv`（generator 形式）の2つを書き出す。

| 引数 | 意味 |
|---|---|
| `--window s_lo:s_hi` | 動かす区間。複数指定可 |
| `--floor` | 窓の内側で確保する壁までの最小距離[m] |
| `--taper` | 窓の外側で移動量を0へ戻すまでの長さ[m] |
| `--length` | 遠回りを罰する重み。0 だと曲率だけを見る |
| `--kappa-max` | 許す最大曲率[1/m]。既定 0.190 |

### なぜ全周ではなく局所か

全周を再最適化すると、問題を起こしていないコーナーぶんの挙動と、そこに乗っている
全パラメータの調整が一度に変わる。過去に全周版で壁2件を出して差し戻している。
**動かす区間を明示的に切る。**

### 派生列は「作り直さず、差分を当てる」

元CSVの `psi` / `kappa` / `vx` は別のパイプラインで作られていて、ここで一から
計算し直すと、1点も動かしていない区間まで psi が中央値 0.04rad・vx が最大 0.5m/s
ずれる。`reopt_line.py` は元の列に差分だけを加算する。

### `--kappa-max` の決め方

**`mpc_kappa.py` の値で見ること。** CSVの `kappa` 列でも350点の幾何でもない。
v_ref を落とさない上限は `kappa = ay_max / v_cap^2`（現行値 18 / 9.6^2 = 0.195）。
`v_cap` はレースラインCSVの `vx_mps` の上限 9.6 m/s であって、
`config.yaml` の `v_max: 50.0` ではない。

```
python3 aichallenge/utils/mpc_kappa.py traj_mincurv_opt2.csv traj_mincurv_t48.csv
```

コーナーごとに「MPC が見る |k|max」と「v_ref の最小」を新旧で並べる。

---

## 現行ライン `traj_mincurv_t48`（2026-08-07）

`traj_mincurv_opt2` の T4/T8 だけを壁から離したもの。

### 経緯

race43 の敗因は T4/T8 での**単独の壁衝突4件**だった。急減速（0.2秒で3m/s以上）は
レース全体で6件、うち4件が T4/T8 で、いずれも相手が18m以上離れていた:

```
t=130.6 T8 s=277 v=6.11m/s 実クリアランス1.39m
t=228.5 T8 s=279 v=6.37m/s 実クリアランス1.57m
t=270.4 T4 s=186 v=5.20m/s 実クリアランス1.39m
t=409.9 T8 s=268 v=6.29m/s 実クリアランス1.02m（左壁）
```

波形は 0.06秒で 6.05→0.77m/s（−57m/s²）。以後その場に固定され、停止から
5m/s 復帰までのロスは 12.0 / 12.0 / 14.9 / 74.5 = **合計113.4秒**。

T4 と T8 だけが「左→ハード右」のS字（T4: s=164 κ=+0.05 → s=172 −0.16 /
T8: s=271 +0.13 → s=279 −0.156）で、そこで追従誤差が壁余裕を食い潰す。
勝った相手は同じ右コーナーを **2m 外側**（横偏差 +1.2〜+2.2m）から ~5m/s で
回っていた。

### 生成コマンドと結果

```
python3 aichallenge/utils/reopt_line.py --floor 2.15 --taper 20 --length 100 \
    --window 160:195 --window 258:305 --out env/final_ver3/traj_mincurv_t48.csv
```

衝突4地点の壁余裕: s=186 2.21→2.29 / s=268 2.07→2.32 /
s=277 1.92→2.23 / s=279 1.81→2.15 m。1周 342.67 → 343.65m。
全周の最小余裕は 1.79m のまま悪化なし。窓の外の移動は 0.0e+00 m。

### 実測したコスト（eval 3本・すべてペナルティ0）

| 案 | eval 合計 | 対 opt2 |
|---|---|---|
| `opt2`（基準） | 240.09 s | — |
| floor 2.30 / taper 12 | 248.84 s | +8.75 s |
| **floor 2.15 / taper 20** | **244.88 s** | **+4.79 s** ← 採用 |

T8 のクリアランスを 0.15m 譲るだけでコストがほぼ半減したので後者を採用。
確実な −4.79秒に対し、回収できる可能性があるのが 113.4秒。

**このコストは v_ref の低下ではない。** `mpc_kappa.py` で測ると T8 の v_ref は
9.60m/s のまま、T4 だけ 9.21 に落ちるだけ。壁から離すとS字の曲率が上がり
**追従そのものが重くなる**のが正体。

### eval ではこの変更の利益は測れない

1台構成では壁衝突が起きないので `opt2` も `t48` もペナルティ0になる。
**コストだけが見えて利益が見えない**ので、eval の数字だけで否決しないこと。

---

## 壁余裕の下限について

`opt2` は全周ほぼ 1.79〜1.85m の壁余裕で走っていた。「1.79m が下限」という
以前の結論は、race43 のデータで否定された（衝突はいずれも実クリアランス
1.0〜1.6m で発生）。ただし全周を一律に上げるとラップが伸びるので、
**衝突が実際に起きた区間だけを上げる**のが現在の方針。


---

## 走行線は 2 箇所にコピーがある（2026-08-27 確認）

同じ線が**別パッケージに 2 本**あり、**別々の列形式**で置かれている:

    MPPI  multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_t48.csv
          （s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2）← config.yaml が読む
    PP    simple_trajectory_generator/data/traj_mincurv_t48_final_ver3.csv
          （x, y, z, x_quat…, speed）← reference.launch.xml の base_raceline_file が読む

**現在は座標が完全に一致している**（最大差 0.0000m・350 点）。
⚠️ **線を変えるときは 2 本とも差し替えること。** 片方だけ変えると、MPPI と PP が
**別の線を走る**（現行は BT/PP が影なので表に出ないが、決勝で PP 側を使うなら効く）。
コリドー（`corridor_t48.csv`）も同じ線から `make_corridor.py` で作り直すこと
（契約は「コリドーの生成と利用の契約」の節）。

⚠️ `traj_mincurv_opt.csv` / `corridor_opt.csv` を指す記述が
`reference.launch.xml:32,280` と `boost_supervisor.launch.xml:8` に残っているが、
**いずれもコメントで、live な `<param>` は無い**（実際に読まれるのは t48）。
＝ **「別の線が生きている経路」は無い。** ただし**コメントが古い**ので、
読んで「opt を使っている」と誤解しないこと。
