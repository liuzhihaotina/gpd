#!/usr/bin/env bash
# 阶段 0（云侧执行）：clean URDF → USD
# 前置：230 已把 assets 传至 /root/autodl-tmp/isaac_smoke/assets/
#       （armpi_ultra_clean.urdf + armpi_ultra_description/ 含 meshes）
# 用法（云上）：bash /root/autodl-tmp/isaac_smoke/assets/11_convert_usd.sh
set -eo pipefail
export PATH=/root/autodl-tmp/bin:$PATH
BASE=/root/autodl-tmp/isaac_smoke
cd "$BASE/IsaacLab"

# importers extra 若未装会触发下载 → 需要隧道代理（230 上 ssh -R 17890:127.0.0.1:7890）
if [ -n "$USE_TUNNEL" ]; then
  export http_proxy=http://127.0.0.1:17890 https_proxy=http://127.0.0.1:17890
  export no_proxy=localhost,127.0.0.1
fi

uv run --frozen --extra importers isaaclab -p scripts/tools/convert_urdf.py \
  "$BASE/assets/armpi_ultra_clean.urdf" \
  "$BASE/assets/usd" \
  --fix_base \
  --ros_package_path armpi_ultra_description "$BASE/assets/armpi_ultra_description" \
  --joint_stiffness 0.0 \
  --joint_damping 0.0 \
  --joint_target_type none \
  2>&1 | tail -40

echo "== 产物："
find "$BASE/assets/usd" -name "*.usd*" | head -10
echo CONVERT_DONE
