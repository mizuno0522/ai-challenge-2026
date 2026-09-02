#!/usr/bin/env bash
# `ay_max` を清走 eval（1台）で ABBA する。2026-08-27 事前登録。
#
#   aichallenge/utils/aymax_ab.sh            # 11.5 対 15.0 を ABBA×2 ＝ 各4本
#   PAIRS=1 aichallenge/utils/aymax_ab.sh    # 短縮（各2本・下見用）
#
# 【なぜ ABBA か】単純な交互（ABAB）だと時間方向のドリフトが片方の腕に偏る。
# ABBA を2回並べると、ドリフトが線形なら両腕の重心が揃う。
#
# 【なぜ eval（1台）か】相手が居ると、ヘアピンの速度は前車追従で決まってしまい
# `ay_max` の効果が測れない（交通中は我々の実 ay が 8.5-10.4 まで落ちる・
# clean では 12.9-13.5 ＝ [[rival93_is_faster_in_corners]]）。交通中の代償は別途見る。
#
# 【陽性対照】`ay_max` は起動ログに出ないので、走行中に `ros2 param get` で
# 実値を読む。読めなかった走行は A/B に使わない（死んだつまみを何度も踏んでいる）。
#
# 判定は事前登録どおり:
#   主指標 清走ラップ中央値（6周のうち1周目を除く5周の中央）
#   拒否条件 隅p10 < 1.30 ／ <0.15m滞在 > 1.0% ／ 壁接触が基準より増
#   採用線 ラップ中央が -0.5秒以上 速く、かつ拒否条件なし
set -u
cd "$(dirname "$0")/../.." || exit 1

VAL_A=${VAL_A:-11.5}
VAL_B=${VAL_B:-15.0}
PAIRS=${PAIRS:-2} # ABBA を何回並べるか
# 途中から再開したいとき用。既定は空＝PAIRS 回の ABBA を組む。
# 例: 5本目まで済んでいるなら ORDER="B B A" で並びが揃う。
ORDER=${ORDER-}
SKIP_LOAD_WAIT=${SKIP_LOAD_WAIT:-0}
DEADLINE=${DEADLINE:-780} # eval のタイムアウト 600秒 + 起動
SETTLE=${SETTLE:-20}
NODE=${NODE:-/mppi_controller}
STAMP=$(date +%Y%m%d-%H%M%S)
MANIFEST=${MANIFEST:-"output/aymax_ab_${STAMP}.manifest"}
# ⚠️ 再開（ORDER 指定）では manifest を消さない。2026-08-27 に、途中再開したら
#    先頭5行を切り捨てて走行の索引を失った（走行データ自体は残っていたので復元できた）。
[ -z "$ORDER" ] && : >"$MANIFEST"
echo "manifest: $MANIFEST  (A=$VAL_A vs B=$VAL_B, ABBA x $PAIRS)"

# ビルド直後は制御周期が落ちる（[[build_then_race_drops_control_rate]]）。
# ⚠️ 途中再開では待たない。待つと再開分だけ条件が変わり、腕の比較に系統差が入る。
while [ "$SKIP_LOAD_WAIT" != "1" ]; do
    load=$(awk '{print $1}' /proc/loadavg)
    awk "BEGIN{exit !($load < 1.5)}" && break
    echo "  load=$load — 1.5 未満まで待つ"
    sleep 60
done

run_one() { # $1 = ラベル(A/B), $2 = ay_max の値
    local lab=$1 val=$2
    docker compose down --remove-orphans >/dev/null 2>&1
    sleep 5
    local RUN LOG start applied marker
    # 目印は **up より前**に作る。後に作ると、自分の走行ディレクトリのほうが
    # 古くなって弾かれうる。
    marker=$(mktemp)
    MPPI_AY_MAX="$val" docker compose up -d autoware-simulator-evaluation >/dev/null 2>&1

    RUN=""
    start=$(date +%s)
    # ⚠️ 「直近4分」で選ぶと、前の走行を強制終了した直後に残る**結果の無い孤児
    #    ディレクトリ**を掴む（2026-08-27 に踏んだ。6本目が別走行の索引になり、
    #    デッドラインまで待ったうえに laps=0 で記録された）。up より新しい物だけ受ける。
    while [ -z "$RUN" ]; do
        RUN=$(find output -maxdepth 1 -mindepth 1 -type d \
            -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' \
            -newer "$marker" -printf '%T@ %f\n' 2>/dev/null |
            sort -rn | head -1 | cut -d' ' -f2)
        [ $(($(date +%s) - start)) -gt 240 ] && break
        [ -z "$RUN" ] && sleep 10
    done
    rm -f "$marker"
    if [ -z "$RUN" ]; then
        echo "  ⚠️ 走行ディレクトリが出来なかった。中止"
        printf '%s\t?\thz=?\tlaps=0\tapplied=?\n' "$lab" >>"$MANIFEST"
        return
    fi
    LOG="output/${RUN}/d1/autoware.log"

    # 陽性対照: 実際に適用された値を走行中に読む。
    # ノードが上がるまで数十秒かかるので、値が読めるまで繰り返す。
    # 一度も読めなかった走行は集計から外す（黙って通すと死んだつまみを見逃す）。
    applied=""
    for _ in $(seq 1 12); do
        applied=$(CMD="ros2 param get ${NODE} ay_max" timeout 120 \
            docker compose run --rm --no-deps autoware-command 2>/dev/null |
            grep -oE '[0-9]+\.[0-9]+' | tail -1)
        [ -n "$applied" ] && break
        sleep 15
    done
    applied=${applied:-?}

    # ⚠️ eval は結果を **d1/ の下**に書く（2台ハーネスは走行ディレクトリ直下）。
    #    ここを1階層間違えると、6周で終わっていても毎回デッドラインまで待つ
    #    （2026-08-27 に踏んだ。1本あたり8分の水増し）。
    while true; do
        [ -f "output/${RUN}/d1/result-summary.json" ] && break
        [ -f "output/${RUN}/result-summary.json" ] && break
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 10
    done
    sleep "$SETTLE"
    docker compose down --remove-orphans >/dev/null 2>&1

    local hz laps
    hz=$(grep -oE 'Ave: [0-9.]+ Hz' "$LOG" 2>/dev/null | grep -oE '[0-9.]+' |
        sort -n | awk '{a[NR]=$1} END{if(NR)printf "%.1f", a[int((NR+1)/2)]}')
    laps=$(python3 -c "
import json,sys
try:
    v=json.load(open('output/${RUN}/d1/result-summary.json'))['vehicles'][0]
    print(v.get('lap_count',0))
except Exception:
    print(0)" 2>/dev/null || true)
    laps=${laps:-0}
    printf '%s\t%s\thz=%s\tlaps=%s\tapplied=%s\n' \
        "$lab" "$RUN" "${hz:-?}" "$laps" "$applied" >>"$MANIFEST"
    echo "  -> ${lab}(ay_max=${val})  ${RUN}  ${hz:-?}Hz  ${laps}周  適用値=${applied}"
    if [ "$applied" = "?" ] || ! awk "BEGIN{exit !($applied == $val)}" 2>/dev/null; then
        echo "     ⚠️ 適用値が ${val} と一致しない。この走行は A/B に使わないこと"
    fi
    if [ -n "${hz-}" ] && awk "BEGIN{exit !($hz < 30)}"; then
        echo "     ⚠️ 30Hz未満。この走行は A/B に使わないこと"
    fi
}

if [ -n "$ORDER" ]; then
    for lab in $ORDER; do
        case "$lab" in
        A) run_one A "$VAL_A" ;;
        B) run_one B "$VAL_B" ;;
        *)
            echo "  ⚠️ 不明なラベル: $lab（A か B）"
            exit 2
            ;;
        esac
    done
else
    for i in $(seq 1 "$PAIRS"); do
        echo "=== ABBA $i/$PAIRS"
        run_one A "$VAL_A"
        run_one B "$VAL_B"
        run_one B "$VAL_B"
        run_one A "$VAL_A"
    done
fi

echo
column -t -s$'\t' "$MANIFEST"
echo
echo "集計: python3 aichallenge/utils/aymax_verdict.py $MANIFEST"
