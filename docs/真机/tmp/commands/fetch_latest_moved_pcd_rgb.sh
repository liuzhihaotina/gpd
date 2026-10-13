#!/usr/bin/env bash
# 下载最新 filtered PCD + RGB；没有 raw 也继续生成 filtered-only 图。
# 只读，不控制机械臂。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
import shlex
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(shlex.quote(ARM_SSH_PASSWORD)); print(shlex.quote(ROBOT_SSH_TARGET))
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
REMOTE_ROOT='/home/ubuntu/gpd/aurora930_ros2_pcd_bridge/pcd'
SELECTOR='/tmp/select_latest_pcd_rgb.py'
SELECTOR_CONTENT=$(cat <<'PY'
from pathlib import Path
root=Path('/home/ubuntu/gpd/aurora930_ros2_pcd_bridge/pcd')
items=[]
for p in root.glob('*.pcd'):
    if p.name.endswith('_raw.pcd'):
        continue
    png=p.with_suffix('.png')
    if png.is_file():
        items.append((p.stat().st_mtime,p,png))
if not items:
    raise SystemExit('NO_MATCHING_PCD_RGB')
_,pcd,png=max(items,key=lambda x:x[0])
print(pcd); print(png)
raw=pcd.with_name(pcd.stem+'_raw.pcd')
print(raw if raw.is_file() else '')
PY
)
PAYLOAD=$(printf '%s' "$SELECTOR_CONTENT" | base64 -w0)
REMOTE_SELECT="printf %s '$PAYLOAD' | base64 -d > '$SELECTOR' && python3 '$SELECTOR'"
mapfile -t PATHS < <(SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE_SELECT")")
REMOTE_PCD="${PATHS[0]}"; REMOTE_PNG="${PATHS[1]}"; REMOTE_RAW="${PATHS[2]:-}"
[[ -n "$REMOTE_PCD" && -n "$REMOTE_PNG" ]] || { echo "未找到匹配 PCD/RGB" >&2; exit 1; }
STEM="$(basename "${REMOTE_PCD%.pcd}")"
LOCAL_DATA=/ws/docs/真机/tmp/data
LOCAL_CHECK=/ws/docs/真机/tmp/check_imgs
mkdir -p "$LOCAL_DATA" "$LOCAL_CHECK"
LOCAL_PCD="$LOCAL_DATA/$STEM.pcd"; LOCAL_PNG="$LOCAL_DATA/$STEM.png"; OUTPUT="$LOCAL_CHECK/${STEM}_filtered_only.png"
fetch() {
  local remote="$1" local_path="$2"
  SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
    "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "cat $(printf '%q' "$remote")")" > "$local_path"
  [[ -s "$local_path" ]] || { echo "下载失败：$remote" >&2; exit 1; }
}
fetch "$REMOTE_PCD" "$LOCAL_PCD"
fetch "$REMOTE_PNG" "$LOCAL_PNG"
echo "PCD=$LOCAL_PCD"
echo "RGB=$LOCAL_PNG"
if [[ -n "$REMOTE_RAW" ]]; then
  LOCAL_RAW="$LOCAL_DATA/${STEM}_raw.pcd"
  fetch "$REMOTE_RAW" "$LOCAL_RAW"
  python3 "$SCRIPT_DIR/../scripts/visualize_raw_filtered.py" --rgb "$LOCAL_PNG" --raw "$LOCAL_RAW" --filtered "$LOCAL_PCD" --output "$LOCAL_CHECK/${STEM}_raw_filtered_compare.png"
else
  python3 "$SCRIPT_DIR/../scripts/visualize_raw_filtered.py" --rgb "$LOCAL_PNG" --filtered "$LOCAL_PCD" --output "$OUTPUT"
fi
echo "检查图=$OUTPUT"
