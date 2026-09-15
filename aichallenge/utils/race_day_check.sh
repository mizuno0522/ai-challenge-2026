#!/bin/bash
# 当日（9/19 SIM 決勝・9/18 事前練習）の 10 分セットアップを 1 コマンドで確認する。
# 手順そのものは runbook §7・台帳「当日運用」タブ。ここは**確認だけ**で、何も変更しない。
#
#   使い方:  aichallenge/utils/race_day_check.sh <出走位置 1-4>
#   例:      aichallenge/utils/race_day_check.sh 3
#
# ⚠️ 走らせる前に運営へ「ros2 コマンドを打ちます」と宣言する（原典の許可条件）。
set -u
POS="${1:-}"
ok(){ printf '  \033[32m✅\033[0m %s\n' "$1"; }
ng(){ printf '  \033[31m❌\033[0m %s\n' "$1"; FAIL=1; }
wr(){ printf '  \033[33m⚠️\033[0m %s\n' "$1"; }
FAIL=0
echo "=== 当日チェック $(date '+%m/%d %H:%M') ==============================="

echo "① 出走位置と ROS_DOMAIN_ID"
if [ -z "$POS" ]; then wr "出走位置を引数で渡すこと（対戦表は 10:30 発表）"; else
  [ "${ROS_DOMAIN_ID:-}" = "$POS" ] && ok "ROS_DOMAIN_ID=$ROS_DOMAIN_ID（出走位置と一致）" \
    || ng "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-未設定} ≠ 出走位置 $POS  → .env と make autoware-bash の両方で直す"
fi

echo "② AWSIM PC への疎通"
if ping -c1 -W2 192.168.10.1 >/dev/null 2>&1; then ok "ping 192.168.10.1 OK"
else ng "AWSIM PC (192.168.10.1) に届かない → LAN ケーブルと固定IP 192.168.10.1N を確認"; fi

echo "③ 自分のコードか（提出物との照合）"
L=aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml
if [ -f "$L" ]; then
  RG=$(grep -oP 'escape_rear_guard_m" value="\$\(env ESCAPE_REAR_GUARD \K[0-9.]+' "$L" 2>/dev/null)
  WC=$(grep -oP 'wall_cut_push_sec" value="\$\(env MPPI_WALL_CUT_PUSH \K[0-9.]+' "$L" 2>/dev/null)
  echo "     escape_rear_guard_m=$RG / wall_cut_push_sec=$WC"
  if [ "$RG" = "0.0" ] && [ "$WC" = "0.0" ]; then ok "F2（SIM 用・0dca9922）の構成"
  elif [ "$RG" = "4.0" ] && [ "$WC" = "1.0" ]; then ok "F1（実機用・44ce0ca6）の構成"
  else ng "どちらの提出物とも一致しない → make download をやり直す"; fi
else ng "launch が見つからない（$L）"; fi

echo "④ ノードとトピック"
if command -v ros2 >/dev/null 2>&1; then
  T=$(timeout 15 ros2 topic list 2>/dev/null)
  echo "$T" | grep -q "^/awsim/" && ok "/awsim/* が見える" || ng "/awsim/* が見えない → AWSIM PC 側の起動と DOMAIN_ID を確認"
  echo "$T" | grep -q "^/control/command/control_cmd" && ok "control_cmd が出ている" || wr "control_cmd がまだ出ていない（起動直後なら待つ）"
  echo "$T" | grep -q "^/v2x/vehicle_positions" && ok "V2X が見える" || wr "V2X がまだ見えない"
else wr "ros2 が無い（make autoware-bash の中で実行すること）"; fi

echo "⑤ 制御周期（29.5 Hz を割らないこと）"
# ログの置き場は土俵で違う: eval は output/<run>/d1/autoware.log・duel4 は output/<run>/d<slot>/autoware.log。
# output/latest/d1/ の symlink が最も確実（09-16 に「別ディレクトリを見張って完了を見落とす」を踏んだ）。
LOG=""
for c in output/latest/d*/autoware.log; do [ -f "$c" ] && LOG="$c"; done
[ -z "$LOG" ] && LOG=$(find output -maxdepth 3 -name autoware.log -newermt '-1 day' 2>/dev/null | head -1)
[ -z "$LOG" ] && LOG=$(ls -t output/*/autoware.log output/*/*/autoware.log 2>/dev/null | head -1)
if [ -n "$LOG" ] && [ -f "$LOG" ]; then
  echo "     ログ: $LOG"
  HZ=$(grep -oP '\[mppi\] Ave:\s*\K[0-9.]+' "$LOG" 2>/dev/null | tail -1)
  [ -n "$HZ" ] && { awk -v h="$HZ" 'BEGIN{exit !(h>=29.5)}' && ok "Ave $HZ Hz" || ng "Ave $HZ Hz ＝ 29.5 割れ。他の重い処理を止める"; } \
                || wr "まだ Hz の行が出ていない"
else wr "走行ログがまだ無い（1 周してから見る）"; fi

echo "⑥ 自己位置（走行前に必ず目視）"
wr "RViz で自車の矢印が実際のグリッドに載っているか目で見る"
wr "ずれていたら Initial Pose Set（公式が許可）→ それでもダメなら make down → make autoware-simulator"

echo "=== 手で打つコマンド（紙にも書いてある） ==========================="
cat <<'TXT'
  ブースト手動  ros2 topic pub --once /awsim/cmd std_msgs/msg/Float32MultiArray "{data: [1.0]}"   （戻す [0.0]）
  ギア 後退/前進 ros2 topic pub --once /control/command/gear_cmd autoware_auto_vehicle_msgs/msg/GearCommand "{command: 20}" / "{command: 2}"
  自動切替の確認 ログに control mode request: success=True が出ているか（SIM は自動・実機だけ人が切替）
TXT
echo "======================================================================"
[ "$FAIL" = "1" ] && { echo "❌ 未解決あり"; exit 1; } || { echo "✅ すべて通過"; exit 0; }
