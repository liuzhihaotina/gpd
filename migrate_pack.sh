#!/usr/bin/env bash
# 迁移包活文件夹管理：pull / push / verify / manifest
# 用法：bash migrate_pack.sh pull|push|verify|manifest [ssh_alias]   （默认 sc10423）
# 约定：pack/cloud/ 为云盘镜像（gitignore）；manifest.sha256 进 git；单实例锁；rsync --partial 断点续传；尺寸+哈希校验。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACK="$HERE/migrate_pack"
CLOUD="$PACK/cloud"
HOST="${2:-sc10423}"
REMOTE="/root/autodl-tmp/isaac_smoke"
mkdir -p "$CLOUD"
case "${1:-}" in
pull|push)
  exec 9>"$PACK/.lock"
  flock -n 9 || { echo "另一个迁移进程在跑，退出"; exit 1; };;
esac

case "${1:-}" in
pull)
  rsync -a --partial --info=stats1 -e "ssh -o BatchMode=yes" \
    --include='assets/' --include='assets/**' \
    --include='runs/' --include='runs/reach/' --include='runs/reach/20261212_182800*/' --include='runs/reach/20261212_182800*/**' \
    --include='runs/lift/' --include='runs/lift/20261213_144656*/' --include='runs/lift/20261213_144656*/**' \
    --include='runs/lift/20261213_152114*/' --include='runs/lift/20261213_152114*/**' \
    --include='runs/distill_student.pt' \
    --exclude='.var_*' --exclude='*.tmp' \
    --exclude='*' \
    "$HOST:$REMOTE/" "$CLOUD/"
  bash "$0" manifest
  ;;
push)
  rsync -a --partial --info=stats1 -e "ssh -o BatchMode=yes" "$CLOUD/" "$HOST:$REMOTE/"
  bash "$0" verify
  ;;
manifest)
  (cd "$CLOUD" && find . -type f | sort | xargs sha256sum) > "$PACK/manifest.sha256"
  (cd "$CLOUD" && find . -type f -printf '%s %p\n' | sort -k2) > "$PACK/manifest.sizes"
  echo "manifest: $(wc -l < "$PACK/manifest.sha256") files, $(du -sh "$CLOUD" | cut -f1)"
  ;;
verify)
  bash "$0" manifest
  ssh -o BatchMode=yes "$HOST" "cd $REMOTE && sha256sum -c -" < <(sed 's| \./| |' "$PACK/manifest.sha256") 2>&1 | { grep -v ': OK$' || true; } | head -20
  echo "verify done (上面无输出=全 OK)"
  ;;
*)
  echo "用法: bash migrate_pack.sh pull|push|verify|manifest [ssh_alias]"; exit 1;;
esac
