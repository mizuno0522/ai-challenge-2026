# 車体寸法とマージンの契約

「この隙間を通れるか」を判断している層が、**車体の真値を一度も読んでいない**。
代わりに層ごとの手置き定数を使っていて、それらが互いに整合していない。
2026-08-08 に一件（走路幅 0.78m の取りこぼし）を修正したが、残りは
経験的に決まった値なので、触るなら根拠を持って触ること。

---

## 真値

`aichallenge/workspace/src/aichallenge_submit/racing_kart_description/config/vehicle_info.param.yaml`

```
wheel_base      1.087   wheel_tread    1.12
front_overhang  0.467   rear_overhang  0.510
left_overhang   0.09    right_overhang 0.09     (= 後輪幅 0.18 の半分)
```

これらから:

```
全幅 = wheel_tread + left + right = 1.12 + 0.09 + 0.09 = 1.30 m
半幅 = 0.650 m
全長 = wheel_base + front + rear  = 1.087 + 0.467 + 0.510 = 2.064 m
```

**この値を参照している計画・制御のソースは存在しない。**
`wheel_tread` / `left_overhang` / `right_overhang` で `bt_navigator` と
`multi_purpose_mpc_ros` を grep すると 0件（2026-08-08 時点）。
launch は `simple_trajectory_generator` や車両記述にはこれらを渡しているが、
「通れるか」を決める2つの層には届いていない。

---

## 各層が使っている値

| 場所 | 値 | 意味 | 真値との関係 |
|---|---|---|---|
| `config.yaml` `bicycle_model.width` | 1.45 | MPC の車体幅 | 全幅 1.30 に対し **+0.15 過大** |
| `config.yaml` `bicycle_model.safety_margin` | 0.906 | MPC が自分を包む円の半径 | 半幅 0.650 の **1.39倍** |
| `racing.yaml` `corridor_margin` | 1.30 | コリドー端から残す余裕 | 半幅の **2倍** |
| `racing.yaml` `min_overtake_clearance` | 1.45 | 追い越しに要る**中心間**距離 | 1.30(接触) + 0.15(余裕)。**妥当** |
| `make_corridor.py` `BT_CORRIDOR_MARGIN` | 1.30 | 生成時に足し戻す値 | `corridor_margin` と一致必須 |

### `min_overtake_clearance` を下げてはいけない

これは**両車の中心間**の横距離。実車幅 1.30m どうしなら、中心間 1.30m は
**車体がちょうど接触する距離**で余裕がゼロになる。1.45 は
「1.30（接触） + 0.15（実余裕）」であって、値としては妥当。

2026-08-08 以前のコメントは「両車の半幅の和=実車1.45m」としていたが算数が違う
（半幅の和は 0.650 + 0.650 = 1.30）。**誤っていたのはコメントであって値ではない。**
「真値どおり 1.30 へ下げる」は誤り。

### `safety_margin` は触らないこと

QP の実行可能性に直結する。ここと同じ領域（`e_y_center_blend`）を触って
壁ペナルティが 4件 → 19件 に増え、QP緩和が 42〜80回 発生して差し戻した実績がある。

---

## コリドーの生成と利用の契約

`corridor*.csv` は `x_m, y_m, ub_m, lb_m` の4列で、ub/lb は
**そのレースライン上の各点から、左右へ何m寄れるか**。

### 生成側（`multi_purpose_mpc_ros/tools/make_corridor.py`）

```python
MPC_SAFETY_MARGIN = 0.906     # config.yaml の bicycle_model.safety_margin
BT_CORRIDOR_MARGIN = 1.30     # racing.yaml の corridor_margin

# 真のクリアランスが MPC_SAFETY_MARGIN を割るまで何m寄れるか
ray = (占有格子の距離変換に沿って探索)
ub  =  ray_left  + BT_CORRIDOR_MARGIN
lb  = -(ray_right + BT_CORRIDOR_MARGIN)
```

意図的に「単純なレイキャスト（最初の占有セルまでの距離）」にしていない。
一方向の距離はコーナーで余地を大きく見せすぎる（実測: レイ 3.40m 対
真のクリアランス 2.44m）。`bt_navigator` がそれを信じて MPC の受け付けない
オフセットを指令し、車が振れるだけで横に出ない、という症状になる。

### 利用側（`bt_navigator`）

```cpp
allowed = min(offset_d, corridor_ub - corridor_margin)
```

### 契約

**`BT_CORRIDOR_MARGIN` は `racing.yaml` の `corridor_margin` と必ず同じ値。**
足し戻す値と引く値が一致してはじめて `allowed == ray` になる。

**2026-08-08 に修正した不整合**: `racing.yaml` は 2026-08-01 に
`corridor_margin` を 0.91 → 1.30 へ上げたが、生成側が 0.91 のまま残っていた。

```
生成:  ub   = ray + 0.91
利用:  room = ub - 1.30 = ray - 0.39
```

片側 0.39m、左右で **0.78m の走路幅を毎周捨てていた**。揃えた結果:

| | 旧 | 新 |
|---|---|---|
| ub 中央値の変化 | — | +0.390 m |
| lb 中央値の変化 | — | −0.390 m |
| コリドー幅の最小 | 4.24 m | 5.06 m |
| 追い越し(1.45m)が片側で成立する割合 | 99.4% | 99.7% |

リプレイでの効果（単一変数・制御周期はどちらも30Hz以上）:
5周 458.0秒 → 442.2秒、脱出 100.6秒 → 81.4秒（−19%）、脱出のログ行数 254 → 198。

### 再生成の手順

レースラインを変えたら**必ず**コリドーも作り直す。ub/lb は
「そのラインから測った余地」なので、別のラインのコリドーは違う幾何に対して
クランプすることになる。

```
cd aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros
python3 multi_purpose_mpc_ros/tools/make_corridor.py <line>.csv <corridor>.csv
```

対応関係:

| ライン | コリドー |
|---|---|
| `traj_mincurv.csv` | `corridor.csv` |
| `traj_mincurv_opt.csv` | `corridor_opt.csv` |
| `traj_mincurv_opt2.csv` | `corridor_opt2.csv` |
| `traj_mincurv_t48.csv` | `corridor_t48.csv` |

---

## 壁の位置と自己位置は正しい

「通れない」の原因が地図なのか自己位置なのか車幅なのかは、占有格子の距離変換で
切り分けられる。実測（2026-08-08）:

| | 車体中心が壁の内側 | 車体が壁と重なる時間 | 最小クリアランス |
|---|---|---|---|
| race46 | **0.0 秒** | 1.3 秒 (0.3%) | 0.36 m |
| race44 | **0.0 秒** | 2.0 秒 (0.4%) | 0.22 m |

車体中心が壁の内側に入った瞬間は一度も無く、車体が重なる 1〜2秒は実際の接触
そのもの。**地図と自己位置は整合している。** 残るのは車幅の扱いだけ。
