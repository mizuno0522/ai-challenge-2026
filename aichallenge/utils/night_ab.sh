#!/usr/bin/env bash
# 夜間バッチ A/B。放置して翌朝に判定が出ている状態を作る。
#
# なぜ要るのか
# ------------
# 2026-08-13 の実測: 罰秒の標準偏差は **129.7**（同一設定・ゴースト固定で
# 5.0 / 84.4 / 258.6）。50秒の差を検出するには各アーム106走行、80秒でも41走行が要る。
# 1走行9.3分なので夜間8時間で約52走行＝**2晩で1つの A/B が決着する**。
# 手で回していた3〜6走行では何も言えなかった（今日それを繰り返した）。
#
# 使い方:
#   # MPPI あり/なしを交互に、各20走行
#   ARM_A="USE_MPPI=false" ARM_B="USE_MPPI=true" PAIRS=20 \
#     aichallenge/utils/night_ab.sh
#
#   # ゴースト相手で、前提パラメータも検証する
#   ARM_A="USE_MPPI=false" ARM_B="USE_MPPI=true" PAIRS=20 \
#     GHOST=ghost_race130_d2.csv EXPECT="/mppi_controller:use_emergency_engage=True" \
#     aichallenge/utils/night_ab.sh
#
#   # 同一設定を N 本（ばらつきの測定。ARM_B を空にする）
#   ARM_A="USE_MPPI=false" ARM_B="" PAIRS=40 aichallenge/utils/night_ab.sh
#
# 集計: python3 aichallenge/utils/night_report.py <manifest>
#
# ⚠️⚠️ **実行中にこのファイルを編集しないこと。** bash はスクリプトを逐次読みするので、
#   走行中に書き換えるとバイト位置がずれて**任意のタイミングで構文エラーになる**。
#   2026-08-15 に実際に踏んだ（28ペアの最終盤で `予期しないトークン )` が出た。
#   幸いデータは無傷だったが、途中で壊れれば数時間ぶんが飛ぶ）。
#   直したいときはバッチの完了を待つか、別名でコピーして起動し直すこと。
set -u
cd "$(dirname "$0")/../.." || exit 1

ARM_A=${ARM_A:-"USE_MPPI=false"}
# ⚠️ ${VAR:-x} は**空文字にも**既定を当てる。ARM_B="" で単一設定を回したいので、
#    未設定のときだけ既定にする ${VAR-x} を使う。2026-08-13 に踏んだ:
#    ARM_B="" のつもりが B=[USE_MPPI=true] になり、40ペア=80走行（12時間超）に
#    なりかけた。起動直後の表示で気付けた。
ARM_B=${ARM_B-"USE_MPPI=true"}
PAIRS=${PAIRS:-20}
GHOST=${GHOST-}
RIVAL_VMAX=${RIVAL_VMAX:-14}
DEADLINE=${DEADLINE:-800}
SETTLE=${SETTLE:-20}
# アームごとに走らせる前処理（ファイルの差し替えなど）。ARM_PRE_A / ARM_PRE_B に
# シェルコマンドを直接入れる。
# ⚠️ 環境変数で切れない差分（参照線・コリドーの CSV など）はこれを使う。
#    異常終了時は下の trap が RESTORE を実行してツリーを戻す。
ARM_PRE_A=${ARM_PRE_A-}
ARM_PRE_B=${ARM_PRE_B-}
RESTORE=${RESTORE-}
# 前提の検証: "<node>:<param>=<期待値>" を空白区切りで複数
# EXPECT_A / EXPECT_B を使うと**アームごとに違う期待値**を検証できる。
# ⚠️ ファイル差し替えで切る A/B では、切替が無言で効かないことがある
#    （2026-08-14 に踏んだ: ARM_PRE のスペース分割で cp の引数が消えていた）。
#    アームごとに実値を読めば、その走行を無効として記録できる。
EXPECT=${EXPECT-}
EXPECT_A=${EXPECT_A-}
EXPECT_B=${EXPECT_B-}
# 妥当性ゲート（memory: control_rate_gate_is_blind_with_selector）
# 【実データで較正・2026-08-13】健全な走行でも一時的な落ち込みは普通に出る。
# ゴーストA/B 6本の実測: 中央 34.4-38.5Hz なのに 30Hz未満の窓が 1-4件あった。
# 「30未満が1件でも無効」にすると健全な走行の半分を捨てる（実際6本中3本を捨てた）。
# 判定は**中央**を主に置き、窓数は「全体の3割を超えたら」に緩める。
# ⚠️ 汚染された走行（別セッションの docker build と並走）は中央30.16・9窓中4窓が
#    30未満だった。中央で切れば拾える。
HZ_MIN=${HZ_MIN:-32}
HZ_BAD_FRAC=${HZ_BAD_FRAC:-0.30} # 30Hz未満の窓がこの割合を超えたら無効
# 連続でこれだけ無効が続いたら中止（機械時間を捨てない）
ABORT_AFTER=${ABORT_AFTER:-3}
# 【走行中にツリーが変わるのを検出する・2026-08-14】
# 今日これで**3本のバッチが死んだ**（並行セッションが走行中に参照線 csv や
# bt_navigator を書き換えた）。気付かなければ「途中から別の条件」のデータを
# 何時間も取り続ける。開始時に md5 を記録し、**毎走行の前に照合**して、
# 変わっていたら即中止する。既定は参照線・コリドー・bt_navigator の設定。
GUARD_FILES=${GUARD_FILES-"\
aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_opt2.csv \
aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/corridor_t48.csv \
aichallenge/workspace/build/bt_navigator/bt_navigator_node"}

STAMP=$(date +%Y%m%d-%H%M%S)
MAN=${MAN:-"output/night_${STAMP}.manifest"}
: >"$MAN"
echo "manifest: $MAN"
echo "  A=[$ARM_A]  B=[$ARM_B]  pairs=$PAIRS  ghost=[${GHOST:-なし}]"
echo -e "# arm\trun\thz_med\thz_bad\tlaps\tpen_sec\tpen_n\tvalid\tnote" >>"$MAN"

bad_streak=0

# 監視対象の指紋を取る。ARM_PRE が書き換えるファイル（racing.yaml）は入れないこと。
GUARD_REF=""
for g in $GUARD_FILES; do
    [ -e "$g" ] && GUARD_REF="${GUARD_REF}$(md5sum "$g")
"
done
[ -n "$GUARD_REF" ] && echo "  [監視] $(echo "$GUARD_REF" | grep -c .) ファイルの指紋を記録"

check_guard() {
    local now=""
    for g in $GUARD_FILES; do
        [ -e "$g" ] && now="${now}$(md5sum "$g")
"
    done
    [ "$now" = "$GUARD_REF" ] && return 0
    echo "  ❌ 走行中にツリーが変わった。以下が起動時と違う:"
    diff <(echo "$GUARD_REF") <(echo "$now") | grep '^[<>]' | sed 's/^/      /'
    return 1
}

# 【ツリーを必ず戻す】ファイルを差し替える A/B では、中断時に B のまま残ると
# 以後の走行・提出が汚染される。exit/INT/TERM のいずれでも戻す。
cleanup() { [ -n "$RESTORE" ] && eval "$RESTORE" && echo "  [復元] ツリーを戻した"; }
trap cleanup EXIT INT TERM

apply_arm() { # $1 = A|B
    # ⚠️ スペースで分割してはいけない。コマンド自体にスペースが入るので壊れる
    #    （2026-08-14 に踏んだ: cp の引数が消えて切替が無言で効かなかった）。
    #    そのため専用の変数 ARM_PRE_A / ARM_PRE_B を使う。
    # ⚠️ 引数なしの `return` は直前のコマンドの状態を返す。ARM_PRE が空だと
    #    `[ -n "" ]` の失敗が伝播して「前処理に失敗」で即中止していた
    #    （2026-08-14 に踏んだ。前処理フックを足したとき空の経路を通していない）。
    local pre=
    [ "$1" = "A" ] && pre=${ARM_PRE_A-}
    [ "$1" = "B" ] && pre=${ARM_PRE_B-}
    [ -z "$pre" ] && return 0
    eval "$pre"
}

check_expect() {         # 起動直後に実値を読む。今日4回踏んだ「設定したつもりで効いていない」対策
    local EXPECT=$EXPECT # ローカルに退避してアーム固有の指定を足す
    [ "${1-}" = "A" ] && [ -n "$EXPECT_A" ] && EXPECT="$EXPECT $EXPECT_A"
    [ "${1-}" = "B" ] && [ -n "$EXPECT_B" ] && EXPECT="$EXPECT $EXPECT_B"
    [ -z "${EXPECT// /}" ] && return 0
    local C
    C=$(docker ps --format '{{.Names}}' | grep -E '^1-autoware' | head -1)
    [ -z "$C" ] && {
        echo "  ⚠️ コンテナが見つからない"
        return 1
    }
    # 形式: "node:param=value" を空白区切りで複数指定できる
    #   例) EXPECT="/mppi_controller:use_emergency_engage=False"
    local spec node key want got
    for spec in $EXPECT; do
        node=${spec%%:*}
        key=${spec#*:}
        want=${key#*=}
        key=${key%%=*}
        got=$(timeout 60 docker exec "$C" bash -lc \
            "source /opt/ros/humble/setup.bash 2>/dev/null; ros2 param get $node $key 2>&1 | tail -1")
        case "$got" in *"$want"*) echo "  [確認] $node $key = $want" ;;
        *)
            echo "  ❌ $node $key: 期待[$want] 実際[$got]"
            return 1
            ;;
        esac
    done
    return 0
}

run_one() { # $1 = 環境変数の並び（例 "USE_MPPI=true"）, $2 = アーム名
    local envs=$1 arm=$2 note=""
    make down >/dev/null 2>&1
    sleep 3
    check_guard || {
        echo -e "${arm}\t-\t-\t-\t0\t-\t-\tNO\ttree_changed" >>"$MAN"
        echo "  ❌ 中止（これ以降の走行は前の走行と条件が違う）"
        exit 1
    }
    apply_arm "$arm" || {
        echo "  ❌ アーム $arm の前処理に失敗"
        exit 1
    }
    # ⚠️【起動に時間制限を掛ける・2026-08-16 に追加】**7時間を失った原因はここ**。
    #    AWSIM が起動時に mono クラッシュすると `make overtake-ab` が返ってこず、
    #    下の DEADLINE の待機ループに**一度も入らない**ので永久に止まる。
    #    実測: 16:46 に起動 → シーン未ロードのまま Autoware だけが 7時間回り続けた。
    #    起動は通常60秒以内なので 300秒で切る。
    # shellcheck disable=SC2086
    if ! timeout 300 env $envs HYBRID_PP=false USE_STUCK_RECOVERY=false \
        make overtake-ab RIVAL_SIMPLE=true RIVAL_GHOST="$GHOST" "RIVAL_VMAX=${RIVAL_VMAX}" \
        >/dev/null 2>&1; then
        echo "  ❌ 起動が300秒で完了しなかった。この走行を飛ばす"
        make down >/dev/null 2>&1
        bad_streak=$((bad_streak + 1))
        [ "$bad_streak" -ge "$ABORT_AFTER" ] && {
            echo "  ❌ 起動失敗が続いた。中止"
            exit 1
        }
        return 0
    fi

    local RUN LOG start
    # 最新の走行ディレクトリ。ls を使うと shellcheck(SC2010/SC2012) に掛かるうえ、
    # `ls -1t output | head -1` は **awsim.log を返す**（2026-08-14 実測）。
    # 名前の形で絞ってから mtime で選ぶ。
    RUN=$(find output -maxdepth 1 -mindepth 1 -type d -name '[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -printf '%T@ %f\n' 2>/dev/null | sort -rn | head -1 | cut -d' ' -f2)
    LOG="output/${RUN}/d1/autoware.log"
    start=$(date +%s)

    # 相手が動くかを先に見る（ゴーストCSVの置き場所を間違えて d2 が不動だった事故）
    sleep 60
    if [ -n "$GHOST" ]; then
        if grep -q "File does not exist" "output/${RUN}/d2/autoware.log" 2>/dev/null; then
            echo -e "${arm}\t${RUN}\t-\t-\t0\t-\t-\tNO\tghost_missing" >>"$MAN"
            echo "  ❌ d2 がゴーストを読めていない。中止"
            make down >/dev/null 2>&1
            exit 1
        fi
    fi
    if ! check_expect "$arm"; then
        echo -e "${arm}\t${RUN}\t-\t-\t0\t-\t-\tNO\texpect_mismatch" >>"$MAN"
        make down >/dev/null 2>&1
        exit 1
    fi

    # 【シミュレータの死を検出する・2026-08-15 に追加】
    # 実測: simulator コンテナが起動24秒で exit 255（ログ無し）。autoware は生きたまま
    # なので、車が1周も走れないまま **800秒の打ち切りまで回り、ゴミの走行が記録される**。
    # 利用者が画面を見て気付いた。妥当性ゲート（制御周期）では捕まらない。
    local sim_dead=""
    while true; do
        grep -q 'Lap 6 completed' "$LOG" 2>/dev/null && break
        # 【mono クラッシュを検出する・2026-08-16 に追加】
        # AWSIM が mono クラッシュするとシーンのロードに到達せず、コンテナは生きたまま
        # Autoware だけが回り続ける。終了コードでは捕まらない。
        # ⚠️ awsim.log の更新停止は使えない（**正常な走行でも 1777 バイトで止まる**）。
        if [ -n "${RUN-}" ] && ls "output/${RUN}"/mono_crash*.blob >/dev/null 2>&1; then
            sim_dead=1
            echo "  ❌ AWSIM が mono クラッシュ（mono_crash blob）。この走行を無効にする"
            break
        fi
        if ! docker ps --format '{{.Names}}' | grep -q 'simulator'; then
            # ⚠️【exit 0 でも無効にする・2026-08-15 に再修正】
            #    一度「exit 0 なら AWSIM の自前 timeout による正常終了」として
            #    無効にしない実装にしたが、**誤りだった**。実際には利用者が AWSIM の
            #    ウィンドウで Escape を押すと Unity が終了し、**exit 0 でログも残さず**
            #    走行が4周で切れた（20260815-063352）。mono クラッシュ(exit 139)は
            #    スタックを残すので区別できるが、どちらにせよ**走行は完走していない**。
            #    走行中にコンテナが消えたら、理由を問わず無効にする。
            #    終了コードは原因の切り分け用に記録するだけにする。
            local ec
            ec=$(docker inspect aichallenge-racingkart-simulator-1 \
                --format '{{.State.ExitCode}}' 2>/dev/null || echo "?")
            sim_dead=1
            echo "  ❌ 走行中にシミュレータが消えた（exit ${ec}）。この走行を無効にする"
            echo "     0=外部からの終了（Escapeキー等） / 139=SIGSEGV / その他=異常"
            break
        fi
        [ $(($(date +%s) - start)) -gt "$DEADLINE" ] && break
        sleep 15
    done
    sleep "$SETTLE"
    make down >/dev/null 2>&1

    # 制御周期は**全窓の中央**と**30Hz未満の窓数**で見る（tail -1 は誤る。今日実証）
    local hz_med hz_bad laps pen
    local hz_n
    read -r hz_med hz_bad hz_n < <(
        python3 - "$LOG" <<'PY'
import re,sys,statistics
v=[float(x) for x in re.findall(r'Ave: ([0-9.]+) Hz', open(sys.argv[1],errors='ignore').read())]
print(f"{statistics.median(v):.1f} {sum(1 for x in v if x<30)} {len(v)}" if v else "0 99 0")
PY
    )
    laps=$(grep -c 'Lap [0-9] completed' "$LOG" 2>/dev/null | head -1)
    pen=$(
        python3 - "output/${RUN}/d1-result-details.json" <<'PY'
import json,sys
try:
    d=json.load(open(sys.argv[1])); print(f"{d['penalty_total_seconds']:.1f} {d['penalty_count']}")
except Exception: print("- -")
PY
    )
    local valid=YES
    [ -n "$sim_dead" ] && {
        valid=NO
        note="sim_gone"
    }
    awk "BEGIN{exit !($hz_med < $HZ_MIN)}" && {
        valid=NO
        note="hz_med=${hz_med}"
    }
    awk "BEGIN{exit !($hz_n > 0 && $hz_bad > $hz_n * $HZ_BAD_FRAC)}" &&
        {
            valid=NO
            note="${note}+hz_bad=${hz_bad}/${hz_n}"
        }

    echo -e "${arm}\t${RUN}\t${hz_med}\t${hz_bad}\t${laps}\t${pen}\t${valid}\t${note}" >>"$MAN"
    echo "  [$arm] $RUN  ${hz_med}Hz(悪$hz_bad)  ${laps}周  罰=${pen}  valid=$valid"

    if [ "$valid" = "NO" ]; then bad_streak=$((bad_streak + 1)); else bad_streak=0; fi
    if [ "$bad_streak" -ge "$ABORT_AFTER" ]; then
        echo "  ❌ 無効が ${ABORT_AFTER} 本続いた。中止（機械時間を捨てない）"
        make down >/dev/null 2>&1
        exit 1
    fi
}

for i in $(seq 1 "$PAIRS"); do
    echo "=== $i/$PAIRS  $(date +%H:%M)"
    run_one "$ARM_A" A
    [ -n "$ARM_B" ] && run_one "$ARM_B" B
done
echo "done: $MAN"
python3 "$(dirname "$0")/night_report.py" "$MAN" || true
