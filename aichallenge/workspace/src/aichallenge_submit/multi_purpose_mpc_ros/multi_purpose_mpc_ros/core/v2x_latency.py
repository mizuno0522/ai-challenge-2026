"""V2X の伝送遅延を打ち消す（2026-09-03・台帳 §0.4c-3）。

運営が V2X の車両位置に **100-200 ms の伝送遅延**を入れた。我々の受け口は
**受信時刻**で位置を差分して速度を作っていたので、影響が 2 つ出る。向きが違うので分けて扱う:

  ① **位置が古い**（一定遅延ぶん）… 8 m/s なら **0.8-1.6 m** 後方にずれた相手が見える。
     我々のカプセル margin は 0.35-2.0 m なので**同じ桁＝無視できない**。
  ② **遅延のばらつき**（100→200 ms のジッタ）… 受信間隔が実際の観測間隔と食い違い、
     **速度推定に偽の加減速が乗る**。一次の平滑では打ち消せない。

メッセージは観測時刻を持っている（`V2XVehiclePosition.msg` の
`std_msgs/Header header  # 観測時刻 (stamp)`）ので、

  ・dt を **stamp の差**で取る → ② が消える
  ・位置を **(now − stamp) ぶん外挿** → ① が消える

⚠️ ここは ROS に触らない純関数だけを置く（宿主が重い import を持つと試験から叩けない）。
⚠️ 既定は OFF。`comp <= 0` なら呼び出し側が従来どおり受信時刻を使うこと。
"""
from typing import Optional


def observation_time(msg) -> Optional[float]:
    """観測時刻 [s]。埋まっていなければ None（＝補償できない）。

    車ごとの header を優先し、無ければ配列の header を使う。
    **0 は「未設定」として扱う**（ROS の既定値なので、そのまま引くと
    「遅延＝現在時刻そのもの」という無茶な値になる）。
    """
    heads = [getattr(v, "header", None) for v in getattr(msg, "vehicles", []) or []]
    heads.append(getattr(msg, "header", None))
    for h in heads:
        st = getattr(h, "stamp", None)
        if st is None:
            continue
        t = float(getattr(st, "sec", 0)) + float(getattr(st, "nanosec", 0)) * 1e-9
        if t > 1.0:
            return t
    return None


def resolve(msg, now: float, comp: float):
    """(観測時刻, 遅延, 外挿量) を返す。

    `comp <= 0`（既定）なら **受信時刻・遅延 0・外挿 0** ＝ 従来と一字一句同じ。
    `comp > 0` なら stamp を使い、外挿量は `comp` で頭打ちにする
    （stamp が壊れていても暴走しないための蓋）。
    """
    if comp <= 0.0:
        return now, 0.0, 0.0
    stamp = observation_time(msg)
    if stamp is None:
        return now, 0.0, 0.0
    obs_t = stamp
    lag = max(0.0, now - obs_t)
    return obs_t, lag, min(lag, comp)
