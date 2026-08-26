# surrogate — AWSIM 抜きの高速レース再現（決勝ブランチ B の土台）

目的: 本物の `RaceTactics` + `MPPI`（core/ を import・写しは作らない）を、クラウド bag の相手再生と
簡易 plant で回し、**戦術/コストの少数パラメータを実時間の 100 倍以上で評価する**。

```
extract_race.py  <run.mcap> <run.npz>          # bag → 自車/指令/相手 の時系列
surrogate.py replay <run.npz>                  # 記録した自車軌跡で戦術層だけ再生（検算）
validate.py   <run.npz> <autoware.log>         # 再生の着手 と ログの 🎯 を突き合わせる
surrogate.py race   <run.npz> [--tset k=v] [--mset k=v] [--seed N]   # 閉ループ 1 レース
optimize.py   --npz run74.npz run77.npz run79.npz --gens 8 --pop 8   # CMA-ES
```

データ: `~/aichallenge-archive/surrogate/run{74,77,79}.npz`（git には入れない）。

## 忠実さの限界（先に書く）
- 相手は再生軌跡＝**反応しない**。「相手が譲る／寄せる」は学べない。
- 脱出（escape_executor）は ROS 依存で持たない。詰みは固定コスト `WALL_RESET_SEC` で置き換え。
- plant は後輪基準の自転車モデル＋較正値（ワイヤ 1.639・実現 0.515・τ0.25・加速上限 0.5）。縦の予測誤差 0.6m は残る。
- 幅は `load_ref()` のレイ（ノードは /raw_trajectory から毎回計測）。ゲートの閾は**サロゲートで決めて AWSIM で確認**。
- 絶対秒は較正していない。**同じ npz・同じ seed で設定だけを振ったときの優劣**を読む道具。

## 検算の合格線（最適化に進む前提）
`validate.py` で run74/77/79 の 🎯 とサロゲートの着手が **|Δt|≤3s・|Δs|≤5m で 7 割以上一致**し、
「再生のみ」の着手が帯（通れない帯）に集中しないこと。一致しなければ最適化には進まない。
