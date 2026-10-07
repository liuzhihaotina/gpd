#!/usr/bin/env bash
# =============================================================================
# run_grasp.sh  --  Aurora930 一键抓取流水线
#
#   采集 → 分割定位物体 → 更新 workspace 配置 → 跑 GPD → 出可视化图
#
# 每次物体挪了位置 / 相机换了视角，直接跑这一个脚本即可，不用再手动改三个文件。
#
# 用法:
#   ./run_grasp.sh                 # 全自动: 采一帧新点云 → 一路跑到出图
#   ./run_grasp.sh --pcd FILE      # 跳过采集, 用指定的已有 PCD 跑后半程
#   ./run_grasp.sh --no-capture    # 跳过采集, 用 pcd/ 目录里最新的一帧
#   ./run_grasp.sh --num 3         # 可视化画前 3 个抓取 (默认 1 个最优)
#   ./run_grasp.sh --relaxed        # 白布/低凸起物体：放宽分割阈值
#   ./run_grasp.sh --auto-workspace # 自动扩大 workspace，选首个有抓取的范围
#   ./run_grasp.sh --obj-min-height 0.005 --min-pts 5
#   ./run_grasp.sh --metadata FILE # 保存本次分割物体尺寸 metadata
#   ./run_grasp.sh --object-height M # 已知物理高度写入 metadata，例如28mm写0.028
#
# 分割参数（单位：米；--relaxed 是快捷预设）：
#   --obj-min-height M   物体高于桌面的最小高度，默认 0.008
#   --obj-max-height M   物体高于桌面的最大高度，默认 0.080
#   --max-object-size M  候选最大尺寸，默认 0.060
#   --min-pts N          候选最少点数，默认 10
#   --plane-thresh M     桌面 RANSAC 距离阈值，默认 0.006
#   --metadata FILE      保存本次物体 bbox/估计宽度 JSON
#
# 依赖: ROS2 已 source、相机驱动已在另一个终端启动、GPD 已编译 (build/detect_grasps)
# =============================================================================
set -euo pipefail

# ---- 路径 (自动探测仓库根，兼容开发容器 /ws 和机械臂 /home/ubuntu/gpd) ------
REPO="$(cd "$(dirname "$0")/.." && pwd)"
BRIDGE="$REPO/aurora930_ros2_pcd_bridge"
PCD_DIR="$BRIDGE/pcd"
CFG="$REPO/cfg/aurora930_params.cfg"
VIS_PY="$BRIDGE/visualize_grasps.py"
SEG_PY="$BRIDGE/segment_object.py"
DETECT="$REPO/build/detect_grasps"
CSV="$REPO/gpd_screenshots/grasps.csv"
OUT_PNG="$REPO/gpd_screenshots/grasp_best.png"
OBJECT_METADATA="$REPO/gpd_screenshots/object.json"
OBJECT_HEIGHT=""

# ---- 采集时的滤波参数 (稀疏点云友好: 细体素, 不剥平面, 分割脚本负责去桌面) ----
VOXEL_LEAF=0.002
CROP_Z_MIN=0.15
CROP_Z_MAX=0.80

# ---- 参数解析 ---------------------------------------------------------------
PCD=""
DO_CAPTURE=1
NUM_GRASPS=1
AUTO_WORKSPACE=0
OBJ_MIN_HEIGHT=0.008
OBJ_MAX_HEIGHT=0.080
MAX_OBJECT_SIZE=0.060
MIN_PTS=10
PLANE_THRESH=0.006
while [[ $# -gt 0 ]]; do
  case "$1" in
    --pcd)        PCD="$2"; DO_CAPTURE=0; shift 2 ;;
    --no-capture) DO_CAPTURE=0; shift ;;
    --num)        NUM_GRASPS="$2"; shift 2 ;;
    --auto-workspace) AUTO_WORKSPACE=1; shift ;;
    --relaxed)
      OBJ_MIN_HEIGHT=0.005
      OBJ_MAX_HEIGHT=0.120
      MAX_OBJECT_SIZE=0.100
      MIN_PTS=5
      shift ;;
    --obj-min-height)  OBJ_MIN_HEIGHT="$2"; shift 2 ;;
    --obj-max-height)  OBJ_MAX_HEIGHT="$2"; shift 2 ;;
    --max-object-size) MAX_OBJECT_SIZE="$2"; shift 2 ;;
    --min-pts)         MIN_PTS="$2"; shift 2 ;;
    --plane-thresh)    PLANE_THRESH="$2"; shift 2 ;;
    --config)     CFG="$2"; shift 2 ;;
    --visualizer) VIS_PY="$2"; shift 2 ;;
    --csv)        CSV="$2"; shift 2 ;;
    --out-png)    OUT_PNG="$2"; shift 2 ;;
    --metadata)   OBJECT_METADATA="$2"; shift 2 ;;
    --object-height) OBJECT_HEIGHT="$2"; shift 2 ;;
    -h|--help)    grep '^#' "$0" | sed 's/^# \?//'; exit 0 ;;
    *) echo "未知参数: $1 (用 --help 看用法)"; exit 1 ;;
  esac
done

# 最终输出路径固定保留；auto workspace 的 trial CSV 只放临时目录。
FINAL_CSV="$CSV"

# ---- 本次运行使用临时副本，避免污染仓库配置 -------------------------------
RUN_TMP=""
FINAL_TMP=""
cleanup() {
  [[ -n "$RUN_TMP" && -d "$RUN_TMP" ]] && rm -rf "$RUN_TMP"
  [[ -n "$FINAL_TMP" && -f "$FINAL_TMP" ]] && rm -f "$FINAL_TMP"
  return 0
}
trap cleanup EXIT
RUN_TMP=$(mktemp -d "${TMPDIR:-/tmp}/gpd-run.XXXXXX")
cp "$CFG" "$RUN_TMP/aurora930_params.cfg"
cp "$VIS_PY" "$RUN_TMP/visualize_grasps.py"
# 临时 cfg 使用绝对资源路径；GPD 从 build/ 运行。
sed -i \
  -e "s#^hand_geometry_filename = .*#hand_geometry_filename = $REPO/cfg/hand_geometry.cfg#" \
  -e "s#^image_geometry_filename = .*#image_geometry_filename = $REPO/cfg/image_geometry_15channels.cfg#" \
  -e "s#^weights_file = .*#weights_file = $REPO/models/lenet/15channels/params/#" \
  "$RUN_TMP/aurora930_params.cfg"
CFG="$RUN_TMP/aurora930_params.cfg"
VIS_PY="$RUN_TMP/visualize_grasps.py"

step() { echo -e "\n\033[1;36m==> $*\033[0m"; }
die()  { echo -e "\033[1;31m[错误] $*\033[0m" >&2; exit 1; }

if [[ -n "$OBJECT_HEIGHT" ]]; then
  if ! python3 - "$OBJECT_HEIGHT" <<'PY'
import sys
try:
    height = float(sys.argv[1])
except ValueError:
    raise SystemExit(1)
raise SystemExit(0 if 0.001 <= height <= 0.300 else 1)
PY
  then
    die "--object-height 必须是 0.001~0.300 米之间的数值"
  fi
fi

# ---- 1. 采集一帧新点云 ------------------------------------------------------
if [[ "$DO_CAPTURE" -eq 1 ]]; then
  step "1/5 采集一帧点云 (需要相机驱动已在另一个终端运行)"
  command -v ros2 >/dev/null || die "找不到 ros2, 先 source ROS2 环境"
  ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
    output_dir:="$PCD_DIR" \
    save_every_frame:=false \
    voxel_leaf:="$VOXEL_LEAF" \
    crop_min_z:="$CROP_Z_MIN" crop_max_z:="$CROP_Z_MAX" \
    enable_sor:=true sor_mean_k:=50 sor_stddev:=0.8
  # save_every_frame:=false 存完第一帧就自动退出
else
  step "1/5 跳过采集"
fi

# 没指定 --pcd 就按文件修改时间找最新的一帧 (排除 *_raw.pcd)。
# 使用 sed 而不是 head，避免 set -o pipefail 下上游收到 SIGPIPE。
if [[ -z "$PCD" ]]; then
  PCD=$(
    find "$PCD_DIR" \
      -maxdepth 1 \
      -type f \
      -name '*.pcd' \
      ! -name '*_raw.pcd' \
      -printf '%T@\t%p\n' 2>/dev/null |
    sort -nr |
    sed -n '1p' |
    cut -f2-
  )
fi
[[ -n "$PCD" && -f "$PCD" ]] || die "$PCD_DIR 里没有可用 .pcd 文件"
PCD=$(cd "$(dirname "$PCD")" && pwd)/$(basename "$PCD")  # 转绝对路径 (GPD 在 build/ 下跑)
echo "使用点云: $PCD"
mkdir -p "$(dirname "$OBJECT_METADATA")"

# ---- 2. 分割定位物体, 拿到 workspace ---------------------------------------
step "2/5 分割点云, 定位可抓取物体"
# --emit-workspace: stdout 只吐 6 个数字, 其余日志走 stderr (直接透传给你看)
SEGMENT_EXTRA=()
if [[ -n "$OBJECT_HEIGHT" ]]; then
  SEGMENT_EXTRA+=(--object-height "$OBJECT_HEIGHT")
fi
if ! WS=$(python3 "$SEG_PY" "$PCD" \
  --emit-workspace \
  --obj-min-height "$OBJ_MIN_HEIGHT" \
  --obj-max-height "$OBJ_MAX_HEIGHT" \
  --max-object-size "$MAX_OBJECT_SIZE" \
  --min-pts "$MIN_PTS" \
  --plane-thresh "$PLANE_THRESH" \
  --emit-metadata "$OBJECT_METADATA" \
  "${SEGMENT_EXTRA[@]}"); then
  die "分割没找到合适物体。当前参数: obj-min-height=$OBJ_MIN_HEIGHT obj-max-height=$OBJ_MAX_HEIGHT max-object-size=$MAX_OBJECT_SIZE min-pts=$MIN_PTS plane-thresh=$PLANE_THRESH
       可尝试加 --relaxed，或手动调整分割参数。"
fi
echo "锁定物体 workspace = $WS"
read -r X0 X1 Y0 Y1 Z0 Z1 <<< "$WS"

# ---- 3. 把 workspace 写入本次运行配置 --------------------------------------
step "3/5 更新本次运行配置"
sed -i "s/^workspace = .*/workspace = $WS/" "$CFG"
sed -i "s/^workspace_grasps = .*/workspace_grasps = $WS/" "$CFG"
sed -i "s/^WORKSPACE = .*/WORKSPACE = ($X0, $X1, $Y0, $Y1, $Z0, $Z1)/" "$VIS_PY"
echo "已写入临时配置: $CFG, $VIS_PY"

run_gpd() {
  local cfg="$1"
  local out_csv="$2"
  rm -f "$out_csv"
  set +e
  ( cd "$REPO/build" && GPD_GRASP_CSV="$out_csv" "$DETECT" "$cfg" "$PCD" )
  local rc=$?
  set -e
  [[ -f "$out_csv" ]] || : > "$out_csv"
  return "$rc"
}

workspace_volume() {
  awk -v x0="$1" -v x1="$2" -v y0="$3" -v y1="$4" -v z0="$5" -v z1="$6" \
    'BEGIN { printf "%.9f", (x1-x0)*(y1-y0)*(z1-z0) }'
}

write_workspace() {
  local ws="$1"
  read -r WX0 WX1 WY0 WY1 WZ0 WZ1 <<< "$ws"
  sed -i "s/^workspace = .*/workspace = $ws/" "$CFG"
  sed -i "s/^workspace_grasps = .*/workspace_grasps = $ws/" "$CFG"
  sed -i "s/^WORKSPACE = .*/WORKSPACE = ($WX0, $WX1, $WY0, $WY1, $WZ0, $WZ1)/" "$VIS_PY"
}

if (( AUTO_WORKSPACE == 1 )); then
  step "4/5 自动搜索 workspace"
  read -r BASE_X0 BASE_X1 BASE_Y0 BASE_Y1 BASE_Z0 BASE_Z1 <<< "$WS"
  workspace_candidates=(
    "$WS"
    "$(awk -v x0="$BASE_X0" -v x1="$BASE_X1" -v y0="$BASE_Y0" -v y1="$BASE_Y1" -v z0="$BASE_Z0" -v z1="$BASE_Z1" 'BEGIN { printf "%.3f %.3f %.3f %.3f %.3f %.3f", x0,x1,y0,y1,z0-0.02,z1+0.05 }')"
    "$(awk -v x0="$BASE_X0" -v x1="$BASE_X1" -v y0="$BASE_Y0" -v y1="$BASE_Y1" -v z0="$BASE_Z0" -v z1="$BASE_Z1" 'BEGIN { printf "%.3f %.3f %.3f %.3f %.3f %.3f", x0,x1,y0,y1,z0-0.04,z1+0.10 }')"
    "$(awk -v x0="$BASE_X0" -v x1="$BASE_X1" -v y0="$BASE_Y0" -v y1="$BASE_Y1" -v z0="$BASE_Z0" -v z1="$BASE_Z1" 'BEGIN { printf "%.3f %.3f %.3f %.3f %.3f %.3f", x0,x1,y0,y1,z0-0.06,z1+0.15 }')"
    "$(awk -v x0="$BASE_X0" -v x1="$BASE_X1" -v y0="$BASE_Y0" -v y1="$BASE_Y1" -v z0="$BASE_Z0" -v z1="$BASE_Z1" 'BEGIN { printf "%.3f %.3f %.3f %.3f %.3f %.3f", x0,x1,y0-0.05,y1+0.05,z0-0.06,z1+0.15 }')"
  )
  selected_ws=""
  selected_csv=""
  index=0
  for candidate in "${workspace_candidates[@]}"; do
    index=$((index + 1))
    write_workspace "$candidate"
    trial_csv="$RUN_TMP/grasps-$index.csv"
    echo "  [$index/${#workspace_candidates[@]}] workspace=$candidate"
    run_gpd "$CFG" "$trial_csv" || true
    trial_count=$(($(wc -l < "$trial_csv") - 1))
    (( trial_count < 0 )) && trial_count=0
    echo "    grasp candidates=$trial_count"
    if (( trial_count > 0 )); then
      selected_ws="$candidate"
      selected_csv="$trial_csv"
      break
    fi
  done
  [[ -n "$selected_ws" ]] || die "自动 workspace 搜索未找到抓取候选。请检查 PCD。"
  WS="$selected_ws"
  write_workspace "$WS"
  echo "选中 workspace: $WS"
else
  write_workspace "$WS"
  selected_csv="$RUN_TMP/grasps-single.csv"
  run_gpd "$CFG" "$selected_csv" || true
fi

[[ -n "$selected_csv" && -s "$selected_csv" ]] || die "GPD 没输出抓取。多半是物体点太稀 / workspace 太紧。
       看上面 detect_grasps 的日志, 或重采一帧 (物体离相机近一点)。"
N=$(($(wc -l < "$selected_csv") - 1))
(( N > 0 )) || die "GPD 输出中没有抓取记录；保留原有结果不覆盖。"

# 成功后才原子替换最终 CSV；失败流程不会覆盖上一次有效结果。
mkdir -p "$(dirname "$FINAL_CSV")"
FINAL_TMP="${FINAL_CSV}.tmp.$$"
cp "$selected_csv" "$FINAL_TMP"
mv -f "$FINAL_TMP" "$FINAL_CSV"
FINAL_TMP=""
CSV="$FINAL_CSV"
echo "检测到 $N 个抓取, 已存 $CSV"

# ---- 5. 出可视化图 ----------------------------------------------------------
step "5/5 渲染抓取图 (无需 OpenGL)"
if python3 "$VIS_PY" "$PCD" "$CSV" "$OUT_PNG" "$NUM_GRASPS"; then
  VIS_STATUS="ok"
else
  VIS_STATUS="failed"
  echo "[警告] GPD/metadata/CSV 已成功；可视化失败，通常是 matplotlib 与 NumPy ABI 不兼容。" >&2
  echo "[警告] 未覆盖旧 grasp_best.png；先修复 Python 可视化环境。" >&2
fi

echo -e "\n\033[1;32m完成 ✓\033[0m"
echo "  点云:     $PCD"
echo "  抓取位姿: $CSV   (相机坐标系, 单位 m)"
if [[ "$VIS_STATUS" == "ok" ]]; then
  echo "  可视化:   $OUT_PNG   (红=夹爪, 绿=接近方向)"
else
  echo "  可视化:   失败（不影响 CSV/metadata）"
fi
echo ""
echo "最优抓取 (CSV 第一行 index 0) 就是分数最高的。"
echo "注意: 位姿在【相机坐标系】下, 接机械臂前还要做手眼标定+坐标变换."
