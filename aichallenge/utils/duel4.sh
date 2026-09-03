#!/usr/bin/env bash
# ★決勝（4 台・這う車なし）の土俵: **4 台に別々の版を載せて同じレースで competing させる**。
#
#   ARMS='T3=env...|T8=env...|T15=env...|T15f=env...' ROUNDS=3 aichallenge/utils/duel4.sh
#
# 【なぜ 4 台か】決勝は 4 台。3 台→4 台で罰の事象/車が 0.3 → 3-6 に一桁変わる
# （[[three_cars_clean_four_cars_break]]）。崩れの中身は壁 139/追突 12（151 件の内訳）で、
# **予選の「這う車を抜けない」とは失点源が違う**。よって予選の結論を持ち込まない。
#
# 【配置の打ち消し】4 版 × 4 スロットの**ラテン方格**で 1 ラウンド 4 レース。
# 各版がグリッドの各位置をちょうど 1 回ずつ走る。ROUNDS=3 なら 12 レース。
#
# ⚠️ **制御周期を必ず見ること。** 4 台を 1 台の PC で回すと 30Hz を割ることがある。
#    30Hz 未満の本は比較に使えない（manifest の hz 列に各車の中央値を残す）。
set -u

# 【★排他ロック・2026-09-03】**同時に 2 つ走らせてはいけない。** 共有の docker compose
# プロジェクトと ROS_DOMAIN_ID を使うので、2 つ目が `up` した瞬間に 1 つ目のレースが
# 潰れる。実際に踏んだ: 煙試験を `ROUNDS=1` で流したあと「もう終わったはず」と本番を
# 重ねたら、**ROUNDS=1 は 4 レース（ラテン方格 1 巡）**でまだ走っていて、
# 30-40 秒で終わる壊れた行が 9 本 manifest に入った（hz が全部 `?`）。
# ⚠️ 「終わったはず」で判断しない。**構造で防ぐ。**
_LOCK=/tmp/duel4.lock
exec 9>"$_LOCK"
if ! flock -n 9; then
    echo "duel4.sh は既に走っている（$_LOCK）。二重起動は結果を壊すので中止する。" >&2
    echo "  走っているもの: $(ps -eo pid,etime,args | grep '[d]uel4.sh' | head -1)" >&2
    exit 1
fi
cd "$(dirname "$0")/../.." || exit 1

IFS='|' read -ra _p <<<"${ARMS:?ARMS='名前=env...|名前=env...' を 4 つ指定すること}"
[ "${#_p[@]}" -eq 4 ] || {
    echo "ARMS は 4 腕ちょうど必要"
    exit 1
}
NAMES=()
ENVS=()
for kv in "${_p[@]}"; do
    NAMES+=("${kv%%=*}")
    ENVS+=("${kv#*=}")
done
ROUNDS=${ROUNDS:-3}
DEADLINE=${DEADLINE:-900}
MANIFEST=${MANIFEST:-output/duel4.manifest}
[ -f "$MANIFEST" ] || : >"$MANIFEST"
echo "manifest: $MANIFEST  腕: ${NAMES[*]}  ラウンド: $ROUNDS"

run_one() { # $1 = 回転量（0-3）
    local rot=$1 RUN LD start i slot
    make down >/dev/null 2>&1
    for p in 1 2 3 4; do docker compose -p "$p" down --remove-orphans >/dev/null 2>&1; done
    sleep 8
    RUN=$(date +%Y%m%d-%H%M%S)
    LD="/output/${RUN}"
    mkdir -p "output/${RUN}"

    # 【★土俵を選べるようにする・2026-09-03】既定を **決勝の起動条件**（s2r-final）にした。
    # 上流 dev の s2r-final.sh と突き合わせたら、これまで使っていた qualify（＝クラウド
    # **予選**の再現）とは timeout 600→420・wall-recovery on→off・start-count 5→10 が違い、
    # **未完走率が 0.7%→5.0% に跳ねる**（回帰 35 レースで数え直し）。主指標は完走順なので
    # ここが違うと判定そのものが変わる。旧土俵に戻すには SIM_SCRIPT=qualify。
    LOG_DIR=$LD SIM_MODE="${SIM_SCRIPT:-s2r-final} 4" ROS_DOMAIN_ID=0 docker compose up -d simulator >/dev/null 2>&1
    sleep 5
    local row=""
    for slot in 1 2 3 4; do
        i=$(((slot - 1 + rot) % 4))
        # ★線の A/B（2026-09-03・§31）: 腕が GHOST_RACELINE を明示したときは剥がさない。
        # 既定は剥がす（シェルに残った這う車用の設定が混入するのを防ぐため。這う車は
        # duel3 側の役目で、duel4 は 4 台とも本番構成にする）。
        # ⚠️ ここで無条件に -u していたため、線の A/B で **corridor だけ切り替わり線は base のまま**
        # という最悪の取り違えが 8 レース走った（09-03 07:44 に陽性対照で検出）。
        local unset_ghost=(env -u GHOST_RACELINE)
        case " ${ENVS[$i]} " in *" GHOST_RACELINE="*) unset_ghost=(env) ;; esac
        # shellcheck disable=SC2086  # ${ENVS[$i]} は「VAR=値 VAR=値…」の列＝意図的なワード分割（引用すると腕の env が 1 つの代入に潰れる）
        (env ${ENVS[$i]} LOG_DIR="$LD" ROS_DOMAIN_ID=$slot RECORD_ROSBAG=true RUN_MODE=awsim-no-viz \
            "${unset_ghost[@]}" docker compose -p "$slot" up -d autoware) >/dev/null 2>&1
        row+=$'\t'"d${slot}=${NAMES[$i]}"
    done
    sleep 25

    # 【★シミュレータの死活を見てから開始要求を出す・2026-09-04】
    # AWSIM は mono クラッシュで落ちることがある（この日 03:00 に発生・
    # `simulator-1 Exited (255)` ＋ `mono_crash.mem.*.blob`）。落ちた状態で
    # `make awsim-request-start` を投げると `docker compose run autoware-command` が
    # **無期限にハング**し、**3 時間空回りした**（Autoware 4 台だけが Up のまま）。
    # ⚠️ DEADLINE=900 は「結果 json を待つループ」にしか効かず、その**手前**で詰まっていた。
    #    [[never_wait_on_a_pid]] と同じ形＝「待つ場所すべてに蓋をする」。
    if ! docker compose ps --status running simulator 2>/dev/null | grep -q simulator; then
        echo "  !! AWSIM が起動していない（クラッシュ？）。この 1 本は捨てて次へ" >&2
        make down >/dev/null 2>&1
        sleep 5
        continue
    fi
    # 開始要求そのものにも蓋をする（落ちかけの状態でも詰まらせない）
    timeout 120 make awsim-request-start >/dev/null 2>&1 \
        || echo "  !! 開始要求がタイムアウト（120s）。続行して結果待ちへ" >&2

    start=$(date +%s)
    while true; do
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        # AWSIM が途中で落ちたら結果 json は永遠に出ない。待たずに抜ける。
        if ! docker compose ps --status running simulator 2>/dev/null | grep -q simulator; then
            echo "  !! 走行中に AWSIM が落ちた。この 1 本は捨てて次へ" >&2
            break
        fi
        sleep 15
    done
    sleep 10
    make down >/dev/null 2>&1

    local hz=""
    for slot in 1 2 3 4; do
        local h
        h=$(grep -oE 'Ave: [0-9.]+ Hz' "output/${RUN}/d${slot}/autoware.log" 2>/dev/null |
            grep -oE '[0-9.]+' | sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
        hz+="${h:-?} "
    done
    printf 'rot%s\t%s%s\thz=%s\n' "$rot" "$RUN" "$row" "$hz" >>"$MANIFEST"
    echo "  -> rot${rot} ${RUN}  hz(中央/車): ${hz}"
    python3 - "$RUN" "${NAMES[@]}" "$rot" <<'PY' 2>/dev/null || true
import json, sys, glob
run = sys.argv[1]; names = sys.argv[2:6]; rot = int(sys.argv[6])
res = []
for slot in (1, 2, 3, 4):
    f = glob.glob(f"output/{run}/d{slot}-result-details.json")
    if not f:
        continue
    j = json.load(open(f[0]))
    ev = j.get("penalty_events", [])
    wall = sum(1 for e in ev if e.get("kind") == "wall")
    crash = sum(1 for e in ev if e.get("kind") == "crash")
    res.append((names[(slot - 1 + rot) % 4], slot, j.get("lap_count", 0),
                j.get("total_lap_time", 0.0), wall, crash))
res.sort(key=lambda r: (-r[2], r[3]))
for pos, r in enumerate(res, 1):
    print(f"     {pos}位 {r[0]:5s}(d{r[1]}) 周{r[2]} 総秒 {r[3]:6.1f} 壁{r[4]:2d} 接触{r[5]:2d}")
PY
}

for _ in $(seq 1 "$ROUNDS"); do
    for rot in 0 1 2 3; do run_one "$rot"; done
done
echo "duel4 done"
