#!/usr/bin/env zsh
# 真机一键抓取：相机/SDK启动 -> home -> 采集 -> GPD -> 坐标变换 -> IK -> 抓取
# 运行位置：ArmPiUltra 容器，用户 ubuntu，shell zsh。
#
# 默认只执行到 IK，并要求输入 yes 才驱动机械臂。
#
# 用法：
#   ./scripts/real_grasp.sh
#   ./scripts/real_grasp.sh --dry-run
#   ./scripts/real_grasp.sh --no-capture
#   ./scripts/real_grasp.sh --pcd /path/to/file.pcd
#   ./scripts/real_grasp.sh --yes
#
# 选项：
#   --dry-run             采集/计算/IK，不发送舵机动作
#   --stop-at-pregrasp    执行到预抓取位后停止，不下降和闭爪
#   --yes                 跳过执行前确认
#   --build               强制编译桥接包和 GPD
#   --no-stop             不执行 ~/.stop_ros.sh
#   --keep-ros            脚本结束后保留本脚本启动的 ROS 进程
#   --no-capture          使用 pcd 目录最新点云
#   --pcd FILE            使用指定点云
#   --grasp-index N       只使用指定抓取候选
#   --object-width M      物体宽度，单位米，默认 auto
#   --width-margin M      自动宽度安全余量，默认 0.003m
#   --strict-pitch        严格拒绝 IK 实际 pitch 偏离请求值（默认开启）
#   --no-strict-pitch     关闭严格 pitch 检查（不建议真机使用）
#   --max-pitch-error D   允许 IK pitch 误差，默认 3°
#   --arm-pitch D         覆盖 GPD pitch，使用 ArmPi 可达俯仰角
#   --relaxed             使用放宽分割参数
#   --auto-workspace      运行 run_grasp.sh 自动扩展 workspace
#   --object-height M     已知物理物体高度，写入 object.json（米）
#   --gripper-close-pulse P 夹爪闭合脉冲，默认550（本次木块实测）
#   --capture-timeout N   采集超时秒数，默认 45
#   --no-pull             跳过 git pull

set -e
set -o pipefail

SCRIPT_PATH="${0:A}"
REPO="${REPO:-${SCRIPT_PATH:h:h}}"
BRIDGE="$REPO/aurora930_ros2_pcd_bridge"
PCD_DIR="$BRIDGE/pcd"
CSV="$REPO/gpd_screenshots/grasps.csv"
CAMERA_INFO="/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
CAMERA_LOG="/tmp/real_grasp_camera.log"
SDK_LOG="/tmp/real_grasp_sdk.log"
CAPTURE_LOG="/tmp/real_grasp_capture.log"
TEMP_DIR=""
TEMP_CFG=""
TEMP_VIS=""
RESULT_DIR=""

DO_CAPTURE=1
DRY_RUN=0
STOP_AT_PREGRASP=0
AUTO_YES=0
FORCE_BUILD=0
STOP_ROS=1
KEEP_ROS=0
PCD=""
GRASP_INDEX=-1
OBJECT_WIDTH="auto"
WIDTH_MARGIN="0.003"
STRICT_PITCH=1
MAX_PITCH_ERROR=3.0
ARM_PITCH="auto"
AUTO_WORKSPACE=0
OBJECT_HEIGHT=""
RELAXED=0
GRIPPER_CLOSE_PULSE=550
CAPTURE_TIMEOUT=45
DO_PULL=1

CAMERA_PID=""
SDK_PID=""

red() { print -P "%F{red}$*%f" >&2; }
green() { print -P "%F{green}$*%f"; }
yellow() { print -P "%F{yellow}$*%f"; }
step() { print -P "\n%F{cyan}==> $*%f"; }
die() { red "错误：$*"; exit 1; }

usage() {
  sed -n '2,32p' "$SCRIPT_PATH" | sed 's/^# \?//'
}

while (( $# > 0 )); do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --stop-at-pregrasp) STOP_AT_PREGRASP=1; shift ;;
    --yes) AUTO_YES=1; shift ;;
    --build) FORCE_BUILD=1; shift ;;
    --no-stop) STOP_ROS=0; shift ;;
    --keep-ros) KEEP_ROS=1; shift ;;
    --no-capture) DO_CAPTURE=0; shift ;;
    --pcd)
      (( $# >= 2 )) || die "--pcd 缺少文件路径"
      PCD="$2"; DO_CAPTURE=0; shift 2 ;;
    --grasp-index)
      (( $# >= 2 )) || die "--grasp-index 缺少编号"
      GRASP_INDEX="$2"; shift 2 ;;
    --object-width)
      (( $# >= 2 )) || die "--object-width 缺少数值或 auto"
      OBJECT_WIDTH="$2"; shift 2 ;;
    --width-margin)
      (( $# >= 2 )) || die "--width-margin 缺少米数值"
      WIDTH_MARGIN="$2"; shift 2 ;;
    --strict-pitch) STRICT_PITCH=1; shift ;;
    --no-strict-pitch) STRICT_PITCH=0; shift ;;
    --max-pitch-error)
      (( $# >= 2 )) || die "--max-pitch-error 缺少角度"
      MAX_PITCH_ERROR="$2"; shift 2 ;;
    --arm-pitch)
      (( $# >= 2 )) || die "--arm-pitch 缺少角度"
      ARM_PITCH="$2"; shift 2 ;;
    --object-height)
      (( $# >= 2 )) || die "--object-height 缺少米数值"
      OBJECT_HEIGHT="$2"; shift 2 ;;
    --relaxed) RELAXED=1; shift ;;
    --auto-workspace) AUTO_WORKSPACE=1; shift ;;
    --gripper-close-pulse)
      (( $# >= 2 )) || die "--gripper-close-pulse 缺少脉冲值"
      GRIPPER_CLOSE_PULSE="$2"; shift 2 ;;
    --capture-timeout)
      (( $# >= 2 )) || die "--capture-timeout 缺少秒数"
      CAPTURE_TIMEOUT="$2"; shift 2 ;;
    --no-pull) DO_PULL=0; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知参数：$1；使用 --help 查看用法" ;;
  esac
done

[[ -d "$REPO" ]] || die "仓库不存在：$REPO"
[[ "${USER:-$(id -un)}" == "ubuntu" ]] || die "必须使用 ubuntu 用户运行，当前用户：${USER:-$(id -un)}"
if (( DO_PULL == 1 )); then
  step "更新机械臂仓库"
  (cd "$REPO" && git diff --quiet && git diff --cached --quiet) || die "仓库有未提交修改，停止更新；使用 --no-pull 或先处理 git status"
  (cd "$REPO" && git pull --ff-only) || die "git pull --ff-only 失败"
fi
[[ -f /opt/ros/humble/setup.zsh || -f /opt/ros/humble/setup.bash ]] || die "未找到 ROS2 Humble"
[[ -f "$CAMERA_INFO" ]] || die "未找到手眼标定文件：$CAMERA_INFO"
[[ -f "$REPO/cfg/aurora930_params.cfg" ]] || die "未找到 GPD 配置：$REPO/cfg/aurora930_params.cfg"
[[ -f "$BRIDGE/visualize_grasps.py" ]] || die "未找到可视化脚本：$BRIDGE/visualize_grasps.py"
[[ -x "$BRIDGE/run_grasp.sh" ]] || die "run_grasp.sh 不可执行：$BRIDGE/run_grasp.sh"

source_first() {
  local base="$1"
  if [[ -f "${base}.zsh" ]]; then
    source "${base}.zsh"
  elif [[ -f "${base}.bash" ]]; then
    source "${base}.bash"
  else
    die "未找到环境文件：${base}.zsh 或 ${base}.bash"
  fi
}

export ROS_DOMAIN_ID=100
# ArmPi 厂商 launch 依赖这些环境变量；非交互 zsh 不会自动加载 ~/.zshrc。
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source_first /opt/ros/humble/setup
source_first /home/ubuntu/ros2_ws/install/setup

if [[ ! -f "$REPO/deptrum_ws/install/local_setup.zsh" && ! -f "$REPO/deptrum_ws/install/local_setup.bash" ]]; then
  step "初始化并编译点云桥接包"
  (cd "$REPO" && ./scripts/setup_ws.sh)
fi
# Source 深度相机驱动和桥接包
if [[ -f "$HOME/third_party_ros2/third_party_ws/install/local_setup.zsh" ]]; then
  source "$HOME/third_party_ros2/third_party_ws/install/local_setup.zsh"
else
  source_first "$REPO/deptrum_ws/install/local_setup"
fi
# 桥接包需要从旧的 deptrum_ws.bak 单独加载
if [[ -f "$REPO/deptrum_ws.bak/install/aurora930_ros2_pcd_bridge/share/aurora930_ros2_pcd_bridge/package.zsh" ]]; then
  source "$REPO/deptrum_ws.bak/install/aurora930_ros2_pcd_bridge/share/aurora930_ros2_pcd_bridge/package.zsh"
fi
if [[ -d "$REPO/deptrum_ws.bak/install/aurora930_ros2_pcd_bridge/lib" ]]; then
  export LD_LIBRARY_PATH="$REPO/deptrum_ws.bak/install/aurora930_ros2_pcd_bridge/lib:${LD_LIBRARY_PATH:-}"
fi
set -u

command -v ros2 >/dev/null 2>&1 || die "找不到 ros2"
command -v python3 >/dev/null 2>&1 || die "找不到 python3"

stop_process_group() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

cleanup() {
  local rc=$?
  if (( KEEP_ROS == 0 )); then
    stop_process_group "$CAMERA_PID"
    stop_process_group "$SDK_PID"
  fi
  [[ -n "$TEMP_DIR" && -d "$TEMP_DIR" ]] && rm -rf "$TEMP_DIR"
  if (( rc != 0 )); then
    red "流程失败。相机日志：$CAMERA_LOG；SDK 日志：$SDK_LOG"
  fi
  exit "$rc"
}
trap cleanup EXIT INT TERM

if (( STOP_ROS == 1 )) && [[ -x "$HOME/.stop_ros.sh" ]]; then
  step "停止自动启动 ROS"
  set +e
  "$HOME/.stop_ros.sh"
  stop_rc=$?
  set -e
  (( stop_rc == 0 || stop_rc == 137 )) || die "~/.stop_ros.sh 执行失败，退出码：$stop_rc"
fi

TEMP_DIR=$(mktemp -d /tmp/real_grasp.XXXXXX)
RESULT_DIR="/home/ubuntu/gpd-run-results/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RESULT_DIR"
TEMP_CFG="$TEMP_DIR/aurora930_params.cfg"
TEMP_VIS="$TEMP_DIR/visualize_grasps.py"
cp "$REPO/cfg/aurora930_params.cfg" "$TEMP_CFG"
cp "$BRIDGE/visualize_grasps.py" "$TEMP_VIS"
# GPD 从 build/ 运行；临时 cfg 使用绝对资源路径，避免 /tmp 相对路径失效。
sed -i \
  -e "s#^hand_geometry_filename = .*#hand_geometry_filename = $REPO/cfg/hand_geometry.cfg#" \
  -e "s#^image_geometry_filename = .*#image_geometry_filename = $REPO/cfg/image_geometry_15channels.cfg#" \
  -e "s#^weights_file = .*#weights_file = $REPO/models/lenet/15channels/params/#" \
  "$TEMP_CFG"

if (( FORCE_BUILD == 1 )) || [[ ! -x "$REPO/build/detect_grasps" ]]; then
  step "编译 GPD"
  mkdir -p "$REPO/build"
  (cd "$REPO/build" && cmake .. && make -j"$(nproc)")
fi
[[ -x "$REPO/build/detect_grasps" ]] || die "GPD 可执行文件不存在：$REPO/build/detect_grasps"

# 离线 dry-run 不启动 ROS，不占用相机或机械臂。
if (( DRY_RUN == 1 && DO_CAPTURE == 0 )); then
  yellow "dry-run + no-capture：离线模式，不启动 ROS"
else
  step "启动深度相机和机械臂 SDK"
  : >| "$CAMERA_LOG"
  : >| "$SDK_LOG"
  setsid ros2 launch peripherals depth_camera.launch.py >| "$CAMERA_LOG" 2>&1 &
  CAMERA_PID=$!
  setsid ros2 launch sdk armpi_ultra.launch.py >| "$SDK_LOG" 2>&1 &
  SDK_PID=$!
fi

wait_for_topic_message() {
  local topic="$1"
  local timeout="$2"
  local start=$SECONDS
  while (( SECONDS - start < timeout )); do
    if timeout 5 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_topic() {
  local topic="$1"
  local timeout="$2"
  local start=$SECONDS
  while (( SECONDS - start < timeout )); do
    if ros2 topic list 2>/dev/null | grep -Fxq "$topic"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

wait_for_service() {
  local service="$1"
  local timeout="$2"
  local start=$SECONDS
  while (( SECONDS - start < timeout )); do
    if ros2 service list 2>/dev/null | grep -Fxq "$service"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

if ! (( DRY_RUN == 1 && DO_CAPTURE == 0 )); then
  wait_for_topic_message /depth_cam/depth_registered/points 30 || die "点云话题无数据，查看 $CAMERA_LOG"
  wait_for_topic_message /depth_cam/rgb/image_raw 30 || die "RGB 话题无数据，查看 $CAMERA_LOG"
  wait_for_topic /servo_controller 30 || die "舵机控制话题未出现，查看 $SDK_LOG"
  wait_for_service /kinematics/set_pose_target 30 || die "IK 服务未出现，查看 $SDK_LOG"
fi

publish() {
  local message="$1"
  ros2 topic pub --once /servo_controller \
    servo_controller_msgs/msg/ServosPosition "$message" >/dev/null
}

HOME_MESSAGE='{duration: 2.0, position_unit: pulse, position: [{id: 6, position: 500}, {id: 5, position: 600}, {id: 4, position: 825}, {id: 3, position: 110}, {id: 2, position: 500}]}'
OPEN_MESSAGE='{duration: 0.5, position_unit: pulse, position: [{id: 1, position: 300}]}'

if (( DRY_RUN == 0 )); then
  step "机械臂回 home，并张开夹爪"
  publish "$HOME_MESSAGE"
  sleep 2.5
  publish "$OPEN_MESSAGE"
  sleep 1
else
  yellow "dry-run：跳过 home 和夹爪动作"
fi

if (( DO_CAPTURE == 1 )); then
  step "采集一帧点云和照片"
  mkdir -p "$PCD_DIR"
  : >| "$CAPTURE_LOG"
  capture_start=$(date +%s)
  set +e
  timeout "${CAPTURE_TIMEOUT}s" ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
    topic_name:=/depth_cam/depth_registered/points \
    image_topic:=/depth_cam/rgb/image_raw \
    output_dir:="$PCD_DIR" \
    save_every_frame:=false >| "$CAPTURE_LOG" 2>&1
  capture_status=$?
  set -e
  (( capture_status == 0 || capture_status == 124 )) || die "点云采集失败，查看 $CAPTURE_LOG"

  PCD=$(find "$PCD_DIR" -maxdepth 1 -type f -name '*.pcd' ! -name '*_raw.pcd' \
    -newermt "@$capture_start" -printf '%T@ %p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -d' ' -f2-)
  [[ -n "$PCD" && -f "$PCD" ]] || die "未找到新 PCD，查看 $CAPTURE_LOG"
else
  step "跳过采集，使用已有点云"
  if [[ -z "$PCD" ]]; then
    PCD=$(find "$PCD_DIR" -maxdepth 1 -type f -name '*.pcd' ! -name '*_raw.pcd' \
      -printf '%T@ %p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -d' ' -f2-)
  fi
  [[ -n "$PCD" && -f "$PCD" ]] || die "没有可用 PCD：$PCD_DIR"
fi

PCD=$(cd "$(dirname "$PCD")" && pwd)/$(basename "$PCD")
print "点云：$PCD"

step "运行分割和 GPD"
RUN_GRASP_ARGS=(
  --pcd "$PCD"
  --num 5
  --config "$TEMP_CFG"
  --visualizer "$TEMP_VIS"
  --csv "$RESULT_DIR/grasps.csv"
  --out-png "$RESULT_DIR/grasp_best.png"
  --metadata "$RESULT_DIR/object.json"
)
if (( RELAXED == 1 )); then
  RUN_GRASP_ARGS+=(--relaxed)
fi
if [[ -n "$OBJECT_HEIGHT" ]]; then
  RUN_GRASP_ARGS+=(--object-height "$OBJECT_HEIGHT")
fi
if (( AUTO_WORKSPACE == 1 )); then
  RUN_GRASP_ARGS+=(--auto-workspace)
fi
(cd "$REPO" && "$BRIDGE/run_grasp.sh" "${RUN_GRASP_ARGS[@]}")
CSV="$RESULT_DIR/grasps.csv"
[[ -f "$CSV" ]] || die "未生成抓取结果：$CSV"

step "坐标变换、候选筛选和 IK"
python3 - "$REPO" "$CSV" "$CAMERA_INFO" "$GRASP_INDEX" "$OBJECT_WIDTH" "$WIDTH_MARGIN" "$STRICT_PITCH" "$MAX_PITCH_ERROR" "$ARM_PITCH" "$DRY_RUN" "$AUTO_YES" "$([[ $DRY_RUN -eq 1 && $DO_CAPTURE -eq 0 ]] && echo 1 || echo 0)" "$GRIPPER_CLOSE_PULSE" "$STOP_AT_PREGRASP" <<'PY'
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

repo = Path(sys.argv[1])
csv_path = Path(sys.argv[2])
camera_info = Path(sys.argv[3])
grasp_index = int(sys.argv[4])
object_width_arg = sys.argv[5]
width_margin = float(sys.argv[6])
strict_pitch = int(sys.argv[7])
max_pitch_error = float(sys.argv[8])
arm_pitch_arg = sys.argv[9]
dry_run = int(sys.argv[10])
auto_yes = int(sys.argv[11])
offline = int(sys.argv[12])
close_pulse = int(sys.argv[13])
stop_at_pregrasp = int(sys.argv[14])
bridge = repo / "aurora930_ros2_pcd_bridge"
sys.path.insert(0, str(bridge))
from gpd_pose_to_arm import (  # noqa: E402
    decompose_to_arm,
    grasp_to_matrix,
    load_grasps,
    load_matrix_yaml,
    quat_to_matrix,
)


def resolve_object_width():
    if object_width_arg.lower() != "auto":
        value = float(object_width_arg)
        if value <= 0:
            raise SystemExit("--object-width 必须大于 0")
        return value, "manual"
    metadata_path = repo / "gpd-run-results"
    candidates = sorted(metadata_path.glob("*/object.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not candidates:
        print("警告：未找到 object.json，跳过物体宽度硬拒绝")
        return None, "unknown"
    try:
        import json
        data = json.loads(candidates[0].read_text())
        estimated = float(data["estimated_width"])
        return estimated + width_margin, f"auto {estimated:.3f}m + margin {width_margin:.3f}m"
    except (OSError, KeyError, TypeError, ValueError) as exc:
        print(f"警告：读取物体尺寸失败，跳过物体宽度硬拒绝：{exc}")
        return None, "unknown"


object_width, width_source = resolve_object_width()
print("物体宽度：", "unknown（仅警告）" if object_width is None else f"{object_width * 1000:.1f}mm ({width_source})")

endpoint = quat_to_matrix(
    0.13112335668766778,
    0.0,
    0.10164082547783326,
    0.8763066800438637,
    0.0,
    0.48175367410171527,
    0.0,
)
hand2cam = load_matrix_yaml(str(camera_info), key="hand2cam_tf_matrix")
grasps = load_grasps(str(csv_path))

if grasp_index >= 0:
    indices = [grasp_index]
else:
    indices = list(range(len(grasps)))


def call_ik(position, pitch):
    # 精确请求一个 pitch；禁止 IK 在宽范围内静默替换成其他俯仰角。
    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 2.0}"
        % (position[0], position[1], position[2], pitch, pitch, pitch)
    )
    result = subprocess.run(
        ["ros2", "service", "call", "/kinematics/set_pose_target",
         "kinematics_msgs/srv/SetRobotPose", request],
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    output = result.stdout + "\n" + result.stderr
    match = re.search(r"pulse\s*(?:=|:)\s*\[([^\]]*)\]", output)
    if not match:
        return None, output
    try:
        pulse = [int(float(x.strip())) for x in match.group(1).split(",") if x.strip()]
    except ValueError:
        return None, output
    if len(pulse) != 5:
        return None, output
    return pulse, output

selected = None
for i in indices:
    if i < 0 or i >= len(grasps):
        continue
    grasp = grasps[i]
    t_cam = grasp_to_matrix(grasp)
    converted = decompose_to_arm(endpoint @ hand2cam @ t_cam)
    pos = converted["position"]
    pitch = float(converted["pitch_deg"])
    yaw = float(converted["yaw_deg"])
    roll = float(converted["roll_lost_deg"])
    width = float(grasp["grasp_width"])
    requested_pitch = pitch if arm_pitch_arg.lower() == "auto" else float(arm_pitch_arg)
    reasons = []
    # 放宽 z 范围：0.02~0.20m（原 0.08~0.15m）
    if not 0.02 <= float(pos[2]) <= 0.20:
        reasons.append("z 不在 0.02~0.20m")
    if object_width is not None and width < object_width:
        reasons.append(f"抓取宽度 {width * 1000:.1f}mm < 所需 {object_width * 1000:.1f}mm")
    elif object_width is None:
        print(f"  警告：未知物体宽度，跳过 width 硬拒绝；grasp width={width * 1000:.1f}mm")
    if abs(yaw) > 45.0:
        reasons.append("yaw 超过 45 度")
    if pitch < 45.0:
        reasons.append("pitch 小于 45 度")
    # 放宽 roll_lost：50 度（原 25 度）
    if not math.isnan(roll) and roll >= 50.0:
        reasons.append(f"roll_lost {roll:.1f}° 不小于 50 度")

    print(
        f"候选 {i}: score={float(grasp['score']):.2f}, "
        f"pos=({pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}), "
        f"pitch={pitch:.1f}, yaw={yaw:.1f}, roll={roll:.1f}, width={width * 1000:.1f}mm"
    )
    if reasons:
        print("  跳过：" + "；".join(reasons))
        continue

    if offline:
        pulse = None
    else:
        pulse, raw = call_ik(pos, requested_pitch)
        if pulse is None:
            print("  跳过：IK 无解或 pulse 格式异常")
            continue
        # IK 服务可能在宽 pitch_range 下返回替代姿态；严格模式拒绝静默降级。
        # call_ik 当前只返回 pulse/raw，重新从响应 rpy 解析实际 pitch。
        actual_pitch = None
        match = re.search(r"rpy\s*=\s*\[([^\]]*)\]", raw)
        if match:
            try:
                rpy = [float(x.strip()) for x in match.group(1).split(",")]
                if len(rpy) >= 2:
                    actual_pitch = rpy[1]
            except ValueError:
                actual_pitch = None
        if strict_pitch:
            if actual_pitch is None:
                print("  跳过：严格 pitch 模式无法解析 IK 实际 rpy")
                continue
            pitch_error = abs(actual_pitch - requested_pitch)
            print(f"  IK 实际 pitch={actual_pitch:.1f}°，请求={requested_pitch:.1f}°，误差={pitch_error:.1f}°")
            if pitch_error > max_pitch_error:
                print(f"  跳过：IK pitch 误差超过 {max_pitch_error:.1f}°")
                continue
    selected = {
        "index": i,
        "position": [float(x) for x in pos],
        "pitch": requested_pitch,
        "gpd_pitch": pitch,
        "yaw": yaw,
        "roll": roll,
        "width": width,
        "pulse": pulse,
        "actual_pitch": actual_pitch if not offline else None,
    }
    break

if selected is None:
    raise SystemExit("没有找到满足安全条件且 IK 有解的候选")

print("\n选中候选：%d" % selected["index"])
print("目标位置：x=%.4f y=%.4f z=%.4f" % tuple(selected["position"]))
print("pitch=%.1f°, yaw=%.1f°, roll_lost=%.1f°" %
      (selected["pitch"], selected["yaw"], selected["roll"]))
if selected["actual_pitch"] is not None:
    print("IK 实际 pitch=%.1f°，请求误差=%.1f°" %
          (selected["actual_pitch"], abs(selected["actual_pitch"] - selected["pitch"])))
if selected["pulse"] is None:
    print("offline：跳过 IK 和舵机动作")
else:
    print("pulse 映射：servo6,5,4,3,2 = %s" % selected["pulse"])

if dry_run:
    print("dry-run：跳过真实机械臂动作")
    raise SystemExit(0)

if not auto_yes:
    answer = input("即将驱动机械臂，确认请输入 yes：").strip()
    if answer != "yes":
        print("未确认，停止。")
        raise SystemExit(0)


def publish(message):
    subprocess.run(
        ["ros2", "topic", "pub", "--once", "/servo_controller",
         "servo_controller_msgs/msg/ServosPosition", message],
        check=True,
        timeout=10,
    )

p = selected["pulse"]
move = (
    "{duration: 2.0, position_unit: pulse, position: "
    "[{id: 6, position: %d}, {id: 5, position: %d}, "
    "{id: 4, position: %d}, {id: 3, position: %d}, "
    "{id: 2, position: %d}]}" % tuple(p)
)

print("张开夹爪")
publish("{duration: 0.5, position_unit: pulse, position: [{id: 1, position: 300}]}")
time.sleep(1.0)
print("移动到抓取位置")
publish(move)
time.sleep(2.5)

if stop_at_pregrasp:
    print("\n=== 已到达预抓取位，停止 ===")
    print("当前硬件状态（ID 6-2）:", p)
    print("接下来请使用视觉伺服精修、下降和闭爪")
    sys.exit(0)

print("闭合夹爪")
publish("{duration: 1.0, position_unit: pulse, position: [{id: 1, position: %d}]}" % close_pulse)
time.sleep(1.5)
print("抬升")
publish(
    "{duration: 1.5, position_unit: pulse, position: "
    "[{id: 5, position: 600}, {id: 4, position: 825}, {id: 3, position: 300}]}"
)
time.sleep(2.0)
print("回 home")
publish(
    "{duration: 2.0, position_unit: pulse, position: "
    "[{id: 6, position: 500}, {id: 5, position: 600}, "
    "{id: 4, position: 825}, {id: 3, position: 110}, {id: 2, position: 500}]}"
)
time.sleep(2.5)
print("松开夹爪")
publish("{duration: 0.5, position_unit: pulse, position: [{id: 1, position: 300}]}")
print("抓取完成")
PY

step "流程完成"
green "PCD：$PCD"
green "抓取结果：$CSV"
green "可视化：$REPO/gpd_screenshots/grasp_best.png"
green "日志：$CAMERA_LOG；$SDK_LOG；$CAPTURE_LOG"
