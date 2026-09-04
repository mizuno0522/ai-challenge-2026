#!/usr/bin/env bash
# 更新版 AWSIM への差し替え（2026-09-03 のアナウンス・§0.4c-4）。
#
#   使い方:
#     aichallenge/utils/awsim_swap.sh status            今どっちが有効か
#     aichallenge/utils/awsim_swap.sh install <zip|dir> 新版を登録する（旧版は消さない）
#     aichallenge/utils/awsim_swap.sh use new|old       有効な版を切り替える
#
# 【なぜ要るか】差し替えると T15/T8/F0 の 100+ レースの基線と比較できなくなる。
# 「戻せること」を先に作ってから差し替える。実体は symlink の張り替えだけ。
#
# ⚠️ 差し替えたら **F0 で新旧 各 8 レース**を走らせて土俵の差分を見ること（§0.4c-4 の手順 2）。
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/aichallenge/simulator"
LIVE="$SIM/AWSIM"          # 走行が見るパス（symlink にする）
OLD="$SIM/AWSIM_old"       # 09-02 までの版（基線を取った版）
NEW="$SIM/AWSIM_new"       # 09-03 配布の決勝版

die() { echo "エラー: $*" >&2; exit 1; }

status() {
  echo "LIVE : $LIVE"
  if [ -L "$LIVE" ]; then echo "  → $(readlink -f "$LIVE")  [symlink＝切替済み]"
  elif [ -d "$LIVE" ]; then echo "  → 実体ディレクトリ  [未切替＝旧版のまま]"
  else echo "  → 無い"; fi
  for d in "$OLD" "$NEW"; do
    [ -d "$d" ] && echo "  在庫: $(basename "$d")  $(du -sh "$d" 2>/dev/null | cut -f1)"
  done
}

# 実体ディレクトリを AWSIM_old へ退避し、LIVE を symlink 化する（初回だけ）
detach() {
  if [ -L "$LIVE" ]; then return 0; fi
  [ -d "$LIVE" ] || die "$LIVE が無い"
  [ -e "$OLD" ] && die "$OLD が既にある。手で確認して（二重退避は危険）"
  echo "旧版を $OLD へ退避（移動・コピーしない＝ディスクを食わない）"
  mv "$LIVE" "$OLD"
  # ⚠️ **相対リンクにすること。** コンテナは同じディレクトリを `/aichallenge/...` に
  # マウントするので、ホストの絶対パス（/home/mizuno/...）で張るとコンテナ内で
  # 解決できず **AWSIM が起動しない**（2026-09-04 に踏んだ）。
  ln -s "$(basename "$OLD")" "$LIVE"
}

case "${1:-status}" in
  status) status ;;
  install)
    src="${2:-}"; [ -n "$src" ] || die "zip かディレクトリを指定して"
    [ -e "$NEW" ] && die "$NEW が既にある。消してからやり直して"
    detach
    if [ -d "$src" ]; then
      cp -a "$src" "$NEW"
    else
      tmp="$(mktemp -d)"; unzip -q "$src" -d "$tmp"
      # AWSIM.x86_64 を含むディレクトリを探して据える
      d="$(dirname "$(find "$tmp" -name 'AWSIM.x86_64' -print -quit)")"
      [ -n "$d" ] && [ -d "$d" ] || die "zip の中に AWSIM.x86_64 が無い"
      mv "$d" "$NEW"; rm -rf "$tmp"
    fi
    chmod +x "$NEW/AWSIM.x86_64"
    echo "登録した: $NEW"
    status
    echo
    echo "次: aichallenge/utils/awsim_swap.sh use new  → F0 で新旧 各 8 レース（§0.4c-4）"
    ;;
  use)
    detach
    case "${2:-}" in
      new) tgt="$NEW" ;;
      old) tgt="$OLD" ;;
      *) die "use new|old" ;;
    esac
    [ -d "$tgt" ] || die "$tgt が無い"
    ln -sfn "$(basename "$tgt")" "$LIVE"   # ⚠️ 相対（コンテナ内でも解決できるように）
    status
    ;;
  *) die "status | install <zip|dir> | use new|old" ;;
esac
