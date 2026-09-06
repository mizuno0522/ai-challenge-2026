#!/usr/bin/env python3
"""パラメータ最適化（CMA-ES）: サロゲートで戦術/コストの少数パラメータを回す。

    python3 optimize.py --npz final4.npz --gens 10 --pop 8 --seeds 3 --workers 8 --out opt.jsonl

★目的関数（小さいほど良い・2026-09-03 改訂）= 平均 [ **完走秒** + 罰の秒 ] ＋ 臆病化のガード

    ⚠️⚠️ **これはレースである。臆病化・チキン化は負けである**（利用者の明示・09-03）。
    SIM 決勝で勝たないと実機決勝に出られない。**完走秒が主役**で、罰はその一部として効く。

    旧版の欠陥（09-03 に修正）:
      ① 罰の係数が固定 15/10 秒 ＝ **実際の罰の秒より重い**。実測では壁 1 件の罰は
         中央 5-7 秒（§32 の帳簿）。15 秒に膨らませると「止まってでも当たらない」解が勝つ。
      ② 未完走のペナルティが `t_max + 残距離/6.9` ＝ **完走との差が小さい**。
         6 周届かないのは決勝では最下位相当なので、もっと重くする。
      ③ **遅い解を排除する項が無い**。罰さえ避ければ何秒かかってもよい設計だった。

    改訂:
      ・罰は **実測の罰秒をそのまま使う**（`ledger` の秒。係数で膨らませない）
      ・未完走は **重い固定罰**（DNF_COST）＋残距離
      ・**臆病化ガード**: 完走秒が基準（BASE_SEC）より遅い分を **2 倍**で課す。
        ＝「1 秒遅くなるなら罰を 2 秒減らせ」という交換比。速さを売って安全を買う解を弾く。

    さらに 09-03 夜の改訂（§45 — 決勝の打ち切りが **420 秒**だと判明した）:
      ・`--t-max` の既定を 330 → **420** へ（決勝と同じ点で 6 周を諦める）
      ・**打ち切り際の崖**: 380 秒を超えた分は 2 倍でなく **6 倍**で課す。
        根拠は旧土俵の実測 p90 = 395 秒で **余裕が 25 秒しかなかった**こと。
        「平均は速いが時々 410 秒」の解は決勝では未完走になるので、
        平均だけを見る目的関数にしない（[[distribution_shape_before_metric]] の目的関数版）。
探索するパラメータと範囲（tactics: t_, mppi: m_）— 小さく保つ。転移しやすいのは閾とゲートの類だけ。
"""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race  # noqa: E402

# (name, lo, hi, kind)
SPACE = [
    ("t_pass_gate_need", 1.6, 3.2, "t"),
    ("t_pass_len_min_m", 6.0, 16.0, "t"),
    ("t_pass_clearance", 1.4, 2.1, "t"),
    ("t_trigger_dist", 10.0, 18.0, "t"),
    ("t_stalk_offset", 0.0, 1.0, "t"),
    ("m_w_obs", 10000.0, 60000.0, "m"),
    ("m_r_safe_lat", 1.5, 2.2, "m"),
    ("m_w_cte", 80.0, 300.0, "m"),
    # ★舵の探索幅（2026-09-07 §75.5・利用者「ステアリングの可動範囲は探索すべき」）。
    # 低速の脱出経路が sigma 0.055 で 0/256・0.40 で 56/256（surrogate.py:67 の実測）＝
    # この軸を空間に入れないと「低速で詰む解」しか見えない。
    ("m_sigma_steer", 0.04, 0.30, "m"),
]
V_FULL = 6.9
# ★臆病化ガード（2026-09-03）。BASE_SEC は base 設定の完走秒の実測中央（サロゲート上）。
# 実行時に --base-sec で上書きする。SLOW_MULT=2.0 ＝ 遅くなる 1 秒は罰 2 秒ぶんの価値がある。
BASE_SEC, SLOW_MULT, DNF_COST = 300.0, 2.0, 200.0
# ★決勝の打ち切り（§45）。DNF は「完走順で最下位」＝ 取り返しがつかないので、
# 打ち切りに近づくこと自体を罰する。CLIFF_SEC を超えた分は SLOW_MULT よりさらに重い。
# 根拠: 旧土俵の実測 p90 が 395 秒で、420 まで余裕 25 秒しかなかった。
# 「速いが時々 410 秒」の解は、決勝では 4 回に 1 回 DNF になる。
CUTOFF_SEC, CLIFF_SEC, CLIFF_MULT = 420.0, 380.0, 6.0


def decode(z):
    tset, mset = {}, {}
    for (name, lo, hi, kind), zi in zip(SPACE, z):
        v = lo + (hi - lo) * (0.5 * (np.tanh(zi) + 1.0))
        (tset if kind == "t" else mset)[name[2:]] = float(v)
    return tset, mset


def cost_one(args):
    """★レースの評価。速さが主役・罰はその一部・遅い解は 2 倍で罰する（09-03 改訂）。"""
    npz, tset, mset, seed, t_max, base_sec = args
    r = race(npz, t_max, tset, mset, seed)
    led = r["ledger"]
    if r["finish_t"] is not None:
        sec = r["finish_t"]
        dnf = 0.0
    else:
        # 6 周に届かないのは決勝では最下位相当。重く。
        sec = t_max + max(0.0, 6.0 - r["laps"]) * 345.0 / V_FULL
        dnf = DNF_COST
    # 罰は実測の秒をそのまま（係数で膨らませない＝「止まってでも当たらない」解を作らない）
    pen = float(led.get("wall_sec", led["wall"] * 5.5)) \
        + float(led.get("rival_sec", led["rival"] * 5.5)) + led["reset_sec"]
    # ★臆病化ガード: base より遅い分を 2 倍で課す（速さを売って安全を買う解を弾く）
    slow = SLOW_MULT * max(0.0, sec - base_sec)
    # ★打ち切り際の崖（09-03）。CLIFF_SEC を超えた秒は SLOW_MULT でなく CLIFF_MULT で課す。
    # 平均が速くても裾が 420 を跨ぐ解は決勝では未完走になるので、平均だけ見る目的関数に
    # しない（[[distribution_shape_before_metric]] の目的関数版）。
    cliff = CLIFF_MULT * max(0.0, sec - CLIFF_SEC)
    return sec + pen + slow + cliff + dnf, r["laps"], led


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--gens", type=int, default=8)
    ap.add_argument("--pop", type=int, default=8)
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--workers", type=int, default=8)
    # ★決勝の打ち切りは 420 秒（§45・上流 dev の s2r-final.sh）。
    # 案内 PDF の「走行 8 分」から 480 秒だと思い込んでいたが、シミュレータの実際の
    # 打ち切りは 420。**サロゲートの打ち切りも決勝に合わせる**。
    # ⚠️ サロゲートは相手を bag 再生で固定した簡略版なので、AWSIM の実秒とは一致しない。
    #    ここは「6 周を諦める点」を決勝と同じ比率にするための設定で、絶対値の一致は狙わない。
    ap.add_argument("--t-max", type=float, default=420.0)
    ap.add_argument("--base-sec", type=float, default=BASE_SEC,
                    help="臆病化ガードの基準秒（base 設定の完走秒の中央）。これより遅い分は 2 倍で罰する")
    # ★出力は必ず「リポジトリ内の日付入り絶対パス」に落とす（2026-09-06 §72.2）。
    # 09-05 の第 1 ラウンドは相対既定 "opt.jsonl" が**揮発する cwd**（セッションの scratchpad）に
    # 書かれて丸ごと消えた。既定を repo/output/surrogate/ の日付入りにし、相対指定も絶対化する。
    ap.add_argument("--out", default=None,
                    help="省略時は <repo>/output/surrogate/opt_<日時>.jsonl（相対指定も絶対化される）")
    a = ap.parse_args()
    import datetime
    _repo = Path(__file__).resolve().parents[3]
    if a.out is None:
        a.out = str(_repo / "output" / "surrogate" /
                    f"opt_{datetime.datetime.now():%Y%m%d-%H%M%S}.jsonl")
    a.out = str(Path(a.out).resolve())
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    print(f"out: {a.out}", flush=True)
    # ★レース走行中は workers を 2 に頭打ち（2026-09-06 §72.2・§65 の構造化）。
    # duel4.lock が保持されている＝ハーネスが走っている。--workers 8 でベンチを
    # 13-17 Hz に落とした自損（§65）を、規律でなくコードで防ぐ。
    try:
        import fcntl
        _lk = open("/tmp/duel4.lock", "a")
        try:
            fcntl.flock(_lk, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(_lk, fcntl.LOCK_UN)  # 走っていない: すぐ返す（lock は消さない）
        except OSError:
            if a.workers > 2:
                print(f"⚠️ レース走行中（duel4.lock 保持中）: workers {a.workers} → 2 に制限（§65）",
                      flush=True)
                a.workers = 2
        _lk.close()
    except Exception:
        pass
    import cma
    es = cma.CMAEvolutionStrategy(np.zeros(len(SPACE)), 0.6, {"popsize": a.pop, "seed": 1, "verbose": -9})
    pool = mp.Pool(a.workers)
    with open(a.out, "a") as fo:
        for g in range(a.gens):
            Z = es.ask()
            jobs, owner = [], []
            for i, z in enumerate(Z):
                tset, mset = decode(z)
                for npz in a.npz:
                    for sd in range(a.seeds):
                        jobs.append((npz, tset, mset, sd, a.t_max, a.base_sec)); owner.append(i)
            res = pool.map(cost_one, jobs)
            f = np.zeros(len(Z)); n = np.zeros(len(Z))
            for o, (c, _, _) in zip(owner, res):
                f[o] += c; n[o] += 1
            f = f / n
            es.tell(Z, list(f))
            best = int(np.argmin(f))
            tset, mset = decode(Z[best])
            rec = dict(gen=g, best=float(f[best]), mean=float(f.mean()), tset=tset, mset=mset,
                       details=[(jobs[k][0], res[k][1], res[k][2]) for k in range(len(jobs)) if owner[k] == best])
            fo.write(json.dumps(rec, ensure_ascii=False) + "\n"); fo.flush()
            print(f"gen {g}: best {f[best]:.1f} mean {f.mean():.1f} {tset} {mset}", flush=True)
    pool.close()
    # ★完走サマリ（2026-09-06 §72.2）: 「判定を台帳に書くまでが 1 ラウンド」。
    # 平坦なら平坦と書けるだけの材料をここで必ず出す。
    print(f"done: {a.gens} gens -> {a.out}", flush=True)
    print("★この結果の判定（採用/平坦/持ち越し）を台帳 issue_tree_traffic_loss.md に書くこと", flush=True)


if __name__ == "__main__":
    main()
