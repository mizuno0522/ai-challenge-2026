#!/usr/bin/env python3
"""レース走行の要約（ラップ / ペナルティ内訳 / 制御周期）を1画面で出す。

使い方:
    python3 aichallenge/utils/race_report.py output/20260731-003129

【なぜ制御周期を必ず見るか・2026-07-31】
1台のPCで3台ぶんの Autoware と AWSIM を同時に回すと CPU が飽和し、mpc_controller の
制御周期が 40Hz から 13.6Hz まで落ちる。指令の中身（操舵の rms も高周波成分も）は
正常なまま、更新が遅れるだけなので、ログを読んでも気づけない。この状態では 8m/s で
最悪 0.8秒＝6.4m のあいだ操舵が更新されず、コース全域で壁に当たる。

実測（/control/command/control_cmd の publish 間隔）:
    クラウド予選 (1台1マシン)      39.7 Hz   dt>50ms  1.2%   壁ペナルティ 前提条件として正常
    ローカル eval (1台)            36.9 Hz   dt>50ms  2.2%   ペナルティ 0
    ローカル qualify (3台・rviz有) 13.6 Hz   dt>50ms 74.1%   壁ペナルティ 49件

つまり「3台で壁に当たる」という観測は、CPU 不足の走行では **ハーネス側の人工物** で
あってコードの欠陥ではない。制御周期が 30Hz を割った走行の結果は、パラメータや
アルゴリズムの A/B に使ってはいけない。
"""
import json
import pathlib
import sys

MIN_HEALTHY_HZ = 30.0


def control_rate(bag_path):
    """control_cmd の publish 周期を返す。mcap を直接読む（ROS 環境不要）。"""
    try:
        from mcap.reader import make_reader
    except ImportError:
        return None
    times = []
    with open(bag_path, "rb") as f:
        for _, ch, rec in make_reader(f).iter_messages(
                topics=["/control/command/control_cmd"]):
            times.append(rec.log_time / 1e9)
    if len(times) < 100:
        return None
    times.sort()
    dt = [b - a for a, b in zip(times, times[1:]) if 0 < b - a < 2]
    dt.sort()
    n = len(dt)
    return {
        "hz": len(times) / (times[-1] - times[0]),
        "p50_ms": dt[n // 2] * 1e3,
        "p95_ms": dt[int(n * 0.95)] * 1e3,
        "over50_pct": 100.0 * sum(1 for d in dt if d > 0.05) / n,
    }


def main(run_dir):
    run = pathlib.Path(run_dir)
    details = sorted(run.glob("d*-result-details.json"))
    if not details:
        sys.exit(f"no d*-result-details.json under {run} "
                 "(qualify.sh writes them into LOG_DIR; older runs left them in /aichallenge)")

    degraded = []
    for path in details:
        veh = path.name.split("-")[0]
        d = json.loads(path.read_text())
        kinds = d["penalty_by_kind"]
        print(f"=== {veh}  laps={len(d['laps'])}  total={d['total_lap_time']:.1f}s  "
              f"finished={d['finished']}")
        print(f"    laps: {[round(x, 1) for x in d['laps']]}")
        print(f"    penalty: {d['penalty_count']} events / {d['penalty_total_seconds']:.1f}s"
              f"   wall={kinds['wall']['count']}({kinds['wall']['total_seconds']:.0f}s)"
              f" crash={kinds['crash']['count']}({kinds['crash']['total_seconds']:.0f}s)"
              f" over={kinds['over']['count']}")

        bags = list(run.glob(f"{veh}/rosbag2_autoware/*.mcap"))
        if not bags:
            print("    control rate: no rosbag (run with RECORD_ROSBAG=true)")
            continue
        r = control_rate(bags[0])
        if r is None:
            print("    control rate: unreadable")
            continue
        flag = "" if r["hz"] >= MIN_HEALTHY_HZ else "   <-- STARVED"
        if r["hz"] < MIN_HEALTHY_HZ:
            degraded.append(veh)
        print(f"    control rate: {r['hz']:.1f} Hz  dt p50 {r['p50_ms']:.0f}ms "
              f"p95 {r['p95_ms']:.0f}ms  dt>50ms {r['over50_pct']:.0f}%{flag}")

    if degraded:
        print(f"\n!!! control loop below {MIN_HEALTHY_HZ:.0f} Hz on {', '.join(degraded)}.")
        print("!!! The host could not keep up. Wall penalties from this run are a harness")
        print("!!! artifact, not a property of the code. Do NOT use it for an A/B.")
        return 1
    print(f"\nAll cars held >= {MIN_HEALTHY_HZ:.0f} Hz; the run is usable for comparison.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
