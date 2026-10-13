#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)";cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD);print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}";TARGET="${C[1]}";PAYLOAD=$(base64 -w0 "$SCRIPT_DIR/capture_rgb_ir_depth_diagnostic.py")
REMOTE=$(cat <<EOF
set -e
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
printf %s '$PAYLOAD' | base64 -d > /tmp/capture_rgb_ir_depth_diagnostic.py
rm -rf /tmp/rgb_ir_depth_diag
python3 /tmp/capture_rgb_ir_depth_diagnostic.py --output-dir /tmp/rgb_ir_depth_diag
cd /tmp && tar czf - rgb_ir_depth_diag
EOF
)
OUT=/ws/docs/真机/tmp/data/rgb_ir_depth_diag_$(date +%Y%m%d_%H%M%S);mkdir -p "$OUT"
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
 "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" > /tmp/rgb_ir_depth_diag.tar.gz
# Remote stdout includes JSON before gzip; use a second binary-only fetch to avoid mixed stream.
REMOTE_FETCH='cd /tmp && tar czf - rgb_ir_depth_diag'
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
 "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE_FETCH")" > /tmp/rgb_ir_depth_diag_clean.tar.gz
tar xzf /tmp/rgb_ir_depth_diag_clean.tar.gz -C "$OUT" --strip-components=1
cat "$OUT/stats.json"
echo "结果目录=$OUT"
