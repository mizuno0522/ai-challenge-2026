#!/bin/bash
#
# ★SIM 決勝（Sim to Real）の起動条件 — 上流 dev の s2r-final.sh を土台にした版。
#
# 【なぜ要るか・2026-09-03】運営が「dev / experiment ブランチを見て予習を」と案内したので
# 読んだところ、**決勝の起動条件が我々の qualify.sh と 3 点で違っていた**。
# qualify.sh は**クラウド予選**を再現したもので（それ自体は正しい）、**決勝は別**だった。
#
#   | フラグ                  | qualify.sh（予選再現） | ★s2r-final（決勝） |
#   |------------------------|----------------------|-------------------|
#   | --timeout              | 600                  | **420**           |
#   | --wall-recovery        | **on**               | **off**           |
#   | --start-count-seconds  | 5                    | **10**            |
#   | --overtaking-lane      | （無し）              | **on**            |
#
# 効く順に:
#   1. **--timeout 420**   我々は 600 で測ってきた。回帰 35 レースの最悪は 428-530 秒＝
#      **決勝なら未完走**になる本が実在する。主指標は完走順なので、これは判定を変える。
#      ⚠️ 案内 PDF の「走行 8 分」から 480 秒だと思っていたが、**シミュレータの実際の
#      打ち切りは 420 秒**。8 分の枠にはカウントダウン等が含まれる。60 秒きつい。
#   2. **--wall-recovery off**  qualify.sh の註釈にあるとおり on では「接触時に速度が
#      1.39m/s へ約10秒固定されてから解放」される。決勝は off ＝ この救済が無い。
#      我々の罰の 92% は壁なので、**壁まわりの測定はすべてこの設定差の上にある**。
#   3. --start-count-seconds 10  発進 0-15 秒を調べてきた区間の頭が 5 秒ずれる。
#
# 【--overtaking-lane について】手元の AWSIM バイナリには**このフラグが無い**
# （Managed/*.dll を UTF-16 込みで走査して 0 件。wall-recovery/handicap/boosts/
#  start-random/ranking は在る）。＝ **更新版 AWSIM を入れるまで BLOCK は再現できない。**
# 未知のフラグで AWSIM が落ちると走行を丸ごと失うので、**バイナリが知っている時だけ**渡す。
#
# 使い方（duel4.sh から）: SIM_MODE="s2r-final 4"
set -u
AWSIM_DIRECTORY=/aichallenge/simulator/AWSIM
export ROS_DOMAIN_ID=0

vehicles="${1:-4}"

# 結果 json はカレントに書かれるので、走行ごとのログディレクトリへ移ってから起動する
# （qualify.sh と同じ理由。放っておくと走行とペナルティの対応が取れなくなる）。
cd "${LOG_DIR:-/output}" || exit 1

# バイナリが知らないフラグは渡さない（未知フラグで落ちると走行を 1 本失う）
extra=()
if strings -a -e s -e l -e b "$AWSIM_DIRECTORY"/AWSIM_Data/Managed/*.dll 2>/dev/null \
        | grep -q -- 'overtaking-lane'; then
    extra+=(--overtaking-lane "${OVERTAKING_LANE:-on}")
else
    echo "[WARN] この AWSIM は --overtaking-lane を持たない（更新版が要る）。省略して続行" >&2
fi

exec "$AWSIM_DIRECTORY/AWSIM.x86_64" \
    --venue citycircuit \
    --start-mode sync \
    --start-count-seconds "${START_COUNT:-10}" \
    --vehicles "${vehicles}" \
    --npcs 0 \
    --boosts 2 \
    --laps "${LAPS:-6}" \
    --timeout "${RACE_TIMEOUT:-420}" \
    --steer-source ackermann \
    --sound off \
    --collisions on \
    --handicap on \
    --wall-recovery "${WALL_RECOVERY:-off}" \
    "${extra[@]}" \
    --start-random off \
    --ranking on \
    --camera off \
    --lidar off \
    --target-fps 30 \
    -logFile "${LOG_DIR:-/output}/awsim_player.log"
# --sound は決勝は on だが測定に無関係で CPU を食うので off のまま（走行結果に効かない）。
# --target-fps 30 はこの PC の都合（qualify.sh の註釈参照）。決勝の会場 PC には不要。
