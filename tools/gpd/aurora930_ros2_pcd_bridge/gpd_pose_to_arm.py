#!/usr/bin/env python3
"""Convert GPD 6-DOF grasps (camera frame) -> ArmPi Ultra base-frame commands.

把 GPD 输出的抓取位姿(相机坐标系)转换成 ArmPi Ultra 机械臂能执行的指令。

背景 / 为什么需要降维:
  - GPD 输出【完整 6-DOF】位姿: 位置 + 3x3 朝向(approach|binormal|axis 三列)。
  - ArmPi Ultra 整机有 6 个舵机：ID 2~6 是 5 个机械臂关节，ID 1 是夹爪开合。
    IK 服务 set_pose_target 只吃 (position[x,y,z], pitch 单个俯仰角)；
    yaw 需由 2 号舵机另行处理。
    => 当前流程可执行的是 xyz + pitch，并计划单独处理 yaw；roll 未接入控制链，不能直接复现任意完整 6D 姿态。
  - 所以这里把 GPD 的完整朝向【投影/降维】成 (pitch, yaw), 会丢失 binormal
    绕 approach 轴的自由度。丢失量在输出里打印出来, 供判断该抓取是否可执行。

坐标变换链(眼在手上 eye-in-hand):
    T_base_grasp = endpoint @ hand2cam @ T_cam_grasp
  - T_cam_grasp : GPD 给的抓取位姿(相机系), 本脚本从 CSV 组装
  - hand2cam    : 手眼标定矩阵(相机系 -> 末端系), 读 camera_info.yaml
  - endpoint    : 拍点云那一刻末端在基座系的 4x4 位姿(FK 实时算)
                  ** 必须和采集点云时的机械臂姿态一致, 否则整条链错位 **

用法:
    python3 gpd_pose_to_arm.py grasps.csv \
        --camera-info /path/to/camera_info.yaml \
        --endpoint endpoint.yaml \
        --index 0

  --endpoint 缺省时用单位阵, 仅把位姿变换到【末端系】做离线核对
  (此时输出的 base-frame 实际是 gripper-frame, 会给出明显警告)。

依赖: numpy, pyyaml (纯离线, 不依赖 ROS)。
"""
import argparse
import json
import math
import sys

import numpy as np

try:
    import yaml
except ImportError:
    yaml = None


def load_grasps(csv_path):
    """Read the GPD grasp CSV written by detect_grasps (GPD_GRASP_CSV)."""
    data = np.genfromtxt(csv_path, delimiter=",", names=True)
    return np.atleast_1d(data)


def grasp_to_matrix(g):
    """Assemble the 4x4 camera-frame grasp pose from one CSV row.

    GPD orientation columns (see hand.h): col0=approach, col1=binormal, col2=axis.
    """
    p = np.array([g["px"], g["py"], g["pz"]])
    approach = np.array([g["approach_x"], g["approach_y"], g["approach_z"]])
    binormal = np.array([g["binormal_x"], g["binormal_y"], g["binormal_z"]])
    axis = np.array([g["axis_x"], g["axis_y"], g["axis_z"]])
    R = np.column_stack((approach, binormal, axis))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def load_matrix_yaml(path, key=None):
    """Load a 4x4 matrix from a YAML file (optionally under a top-level key)."""
    if yaml is None:
        sys.exit("需要 pyyaml: pip install pyyaml")
    with open(path) as f:
        doc = yaml.safe_load(f)
    mat = doc[key] if key else doc
    arr = np.array(mat, dtype=float)
    if arr.shape != (4, 4):
        sys.exit(f"{path} 不是 4x4 矩阵 (得到 {arr.shape})")
    return arr


def quat_to_matrix(x, y, z, qw, qx, qy, qz):
    """Build a 4x4 pose from position + quaternion (w,x,y,z order).

    Mirrors common.xyz_quat_to_mat in the ArmPi project (which also takes w,x,y,z).
    """
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if n < 1e-9:
        sys.exit("四元数模长为 0, 无效")
    qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
    R = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def orthonormalize(R):
    """Re-orthonormalize a rotation matrix via SVD (kills numeric drift)."""
    u, _, vt = np.linalg.svd(R)
    Rn = u @ vt
    if np.linalg.det(Rn) < 0:  # guard against reflection
        u[:, -1] *= -1
        Rn = u @ vt
    return Rn


def decompose_to_arm(T_base_grasp, tool_offset=(0.0, 0.0, 0.0)):
    """Reduce a full 6-DOF base-frame grasp to (position, pitch, yaw).

    Returns dict with position(m), approach_pitch_deg, approach_yaw_deg, and the
    lost-DOF magnitude (roll of the gripper about the approach axis).

    ``tool_offset`` is an explicit base-frame offset for a measured tool/TCP
    correction. It defaults to zero. The retired 2026-07-31 three-point
    compensation ``[+0.010, +0.009, -0.069]`` belonged to the old hand-eye chain
    and must not be re-enabled here; the factory hand2cam supersedes it.
    """
    pos = T_base_grasp[:3, 3].copy()
    offset = np.asarray(tool_offset, dtype=float).reshape(3)
    if not np.isfinite(offset).all():
        raise ValueError('tool_offset must contain three finite metres')
    pos = pos + offset
    R = orthonormalize(T_base_grasp[:3, :3])
    approach = R[:, 0]  # 手朝物体伸的方向, base frame

    # pitch: approach 向下倾多少。approach_z<0 => 向下抓(俯); =0 水平; >0 仰。
    horiz = math.hypot(approach[0], approach[1])
    pitch = math.atan2(-approach[2], horiz)

    # yaw: 2 号舵机要转的角度 = 夹爪【开口方向】的水平方位角。
    #
    # 开口方向是 binormal(R 第二列, 两指张开所沿的轴), 不是 approach。
    # 旧实现用 atan2(approach_y, approach_x) 是错的: 垂直下抓时 approach 近乎
    # 竖直, 它的水平投影只剩噪声, yaw 会在 ±180° 内乱跳(实测 2% 方向噪声
    # 就让 yaw 极差 173°), 于是所有候选都被误判成"2号舵机转不到"。
    #
    # 另外夹爪是两指对称的, binormal 转 180° 是同一个抓取; 对方形截面物体
    # 转 90° 也等价。所以把角度按 90° 周期折叠到 ±45°, 取最小转动量。
    binormal_vec = R[:, 1]
    yaw_raw = math.degrees(math.atan2(binormal_vec[1], binormal_vec[0]))
    yaw_deg = ((yaw_raw + 45.0) % 90.0) - 45.0
    yaw = math.radians(yaw_deg)

    # 丢失的自由度: 夹爪绕 approach 轴的滚转。GPD 的 binormal 相对
    # "竖直平面内的理想 binormal" 转了多少 => 这部分手臂做不出来。
    world_z = np.array([0.0, 0.0, 1.0])
    ref_binormal = np.cross(world_z, approach)
    nb = np.linalg.norm(ref_binormal)
    if nb < 1e-6:  # approach 近乎竖直, 参考方向退化
        roll_lost = float("nan")
    else:
        ref_binormal /= nb
        binormal = R[:, 1]
        cos_r = np.clip(np.dot(binormal, ref_binormal), -1.0, 1.0)
        roll_lost = math.degrees(math.acos(cos_r))

    return {
        "position": pos,
        "pitch_deg": math.degrees(pitch),
        "yaw_deg": math.degrees(yaw),
        "roll_lost_deg": roll_lost,
        "approach": approach,
    }


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("csv", help="GPD grasp CSV (from GPD_GRASP_CSV)")
    ap.add_argument("--camera-info", required=True,
                    help="camera_info.yaml, 含 hand2cam_tf_matrix (相机->末端)")
    ap.add_argument("--endpoint",
                    help="endpoint.yaml: 拍点云那一刻末端在基座系的 4x4 位姿(FK). "
                         "缺省=单位阵, 只变换到末端系做离线核对")
    ap.add_argument("--endpoint-pose", nargs=7, type=float,
                    metavar=("x", "y", "z", "qw", "qx", "qy", "qz"),
                    help="直接粘贴 /kinematics/get_current_pose 返回的位姿: "
                         "position(x y z) + orientation(w x y z). 比手写 4x4 yaml 省事, "
                         "与 --endpoint 二选一")
    ap.add_argument("--index", type=int, default=-1,
                    help="只转第几个抓取(默认 -1 = 全部)")
    ap.add_argument("--object-width", default="auto",
                    help="目标物体宽度(m)；auto=从 --object-metadata 估计。默认 auto")
    ap.add_argument("--object-metadata",
                    help="segment_object.py 输出的 object.json，含 bbox size/estimated_width")
    ap.add_argument("--width-margin", type=float, default=0.003,
                    help="自动估计物体宽度的安全余量(m)，默认 0.003")
    ap.add_argument("--max-yaw", type=float, default=45.0,
                    help="2号舵机可达的 |yaw| 上限(deg)，指夹爪开口方向相对前方的偏转。"
                         "方形物体 90° 对称，折叠到 ±45° 后判断。默认 45°")
    ap.add_argument("--min-pitch", type=float, default=45.0,
                    help="最小接近俯仰(deg). 太小=侧向插入, 容易撞到物体或桌面")
    ap.add_argument("--tool-offset", nargs=3, type=float, default=(0.0, 0.0, 0.0),
                    metavar=("X", "Y", "Z"),
                    help="explicit base-frame tool/TCP offset in metres; default 0. "
                         "The retired three-point hand-eye OFFSET is never applied.")
    args = ap.parse_args()

    object_width = None
    width_source = "none"
    if args.object_width.lower() != "auto":
        try:
            object_width = float(args.object_width)
        except ValueError:
            ap.error("--object-width 必须是米数值或 auto")
        if object_width <= 0:
            ap.error("--object-width 必须大于 0")
        width_source = "manual"
    elif args.object_metadata:
        try:
            with open(args.object_metadata) as f:
                metadata = json.load(f)
            estimated = float(metadata["estimated_width"])
            if estimated <= 0:
                raise ValueError("estimated_width <= 0")
            object_width = estimated + args.width_margin
            width_source = f"auto({estimated:.3f}m + margin {args.width_margin:.3f}m)"
        except (OSError, KeyError, TypeError, ValueError) as exc:
            ap.error(f"读取 --object-metadata 失败: {exc}")

    hand2cam = load_matrix_yaml(args.camera_info, key="hand2cam_tf_matrix")

    have_endpoint = bool(args.endpoint or args.endpoint_pose)
    if args.endpoint_pose:
        x, y, z, qw, qx, qy, qz = args.endpoint_pose
        endpoint = quat_to_matrix(x, y, z, qw, qx, qy, qz)
        frame_name = "base(基座系)"
    elif args.endpoint:
        endpoint = load_matrix_yaml(args.endpoint)
        frame_name = "base(基座系)"
    else:
        endpoint = np.eye(4)
        frame_name = "gripper(末端系)"
        print("\033[1;33m[警告] 未提供 --endpoint/--endpoint-pose, 用单位阵。输出是"
              "【末端系】, 不是基座系, 仅供离线核对变换是否合理。\033[0m", file=sys.stderr)

    grasps = load_grasps(args.csv)
    if args.index >= 0:
        grasps = grasps[args.index:args.index + 1]

    print(f"变换链: T_{frame_name} = endpoint @ hand2cam @ T_cam_grasp")
    print(f"手眼矩阵平移(相机相对末端): {hand2cam[:3, 3].round(4)}")
    print(f"tool_offset (base, m): {tuple(float(v) for v in args.tool_offset)}"
          "  [retired legacy OFFSET not applied]")
    if object_width is None:
        print("物体宽度: auto 未提供 metadata，宽度检查降级为警告")
    else:
        print(f"物体宽度检查: {object_width * 1000:.1f} mm ({width_source})")
    print()

    for i, g in enumerate(grasps):
        idx = int(g["index"]) if "index" in g.dtype.names else i
        T_cam = grasp_to_matrix(g)
        T_out = endpoint @ hand2cam @ T_cam
        r = decompose_to_arm(T_out, tool_offset=args.tool_offset)

        pos = r["position"]
        print(f"=== grasp {idx}  (score={g['score']:.1f}) ===")
        print(f"  {frame_name} 位置 (m): "
              f"x={pos[0]:.4f} y={pos[1]:.4f} z={pos[2]:.4f}")
        print(f"  接近俯仰 pitch = {r['pitch_deg']:.1f} deg  "
              f"(负=向下抓, 0=水平, 正=向上)")
        print(f"  方位 yaw       = {r['yaw_deg']:.1f} deg")
        print(f"  夹爪张宽 width = {g['grasp_width']*1000:.1f} mm  "
              f"(-> utils.set_gripper_size 求舵机角)")
        if math.isnan(r["roll_lost_deg"]):
            print("  丢失自由度: approach 近竖直, roll 无意义(可忽略)")
        else:
            flag = "" if r["roll_lost_deg"] < 25 else "  \033[1;31m<-- 偏大, 该抓取可能不适合 5-DOF 臂\033[0m"
            print(f"  丢失自由度(绕approach滚转) = {r['roll_lost_deg']:.1f} deg{flag}")
        # ---- 可执行性检查（真机踩坑总结）----------------------------------
        # 几何初筛约束；通过不等于 IK 或真机安全，仍需严格 IK 和人工确认：
        #  1. width 必须 >= 物体宽度, 否则夹爪比物体还窄, 一定撞上去（实测 23.7mm vs 37mm 木块 -> 撞歪）
        #  2. |yaw| 超过 2号舵机行程 -> 转不到, 夹爪开口方向和物体不平行
        #  3. pitch 太小 = 侧向插入, 容易先撞到物体侧面（实测 59.8° 撞, 70.6° 安全）
        width_mm = g["grasp_width"] * 1000
        reasons = []
        if object_width is not None and g["grasp_width"] < object_width:
            reasons.append(f"width {width_mm:.1f}mm < 物体 {object_width*1000:.0f}mm(夹爪比物体窄, 会撞)")
        elif object_width is None:
            print(f"  \033[1;33m[警告]\033[0m 未知物体宽度，跳过 width 硬拒绝：grasp width={width_mm:.1f}mm")
        if abs(r["yaw_deg"]) > args.max_yaw:
            reasons.append(f"|yaw| {abs(r['yaw_deg']):.0f}° > {args.max_yaw:.0f}°(2号舵机转不到)")
        if r["pitch_deg"] < args.min_pitch:
            reasons.append(f"pitch {r['pitch_deg']:.0f}° < {args.min_pitch:.0f}°(侧向插入, 易撞)")

        if reasons:
            print("  \033[1;31m[不可执行]\033[0m " + "; ".join(reasons))
        else:
            print("  \033[1;36m[几何初筛通过]\033[0m width/yaw/pitch 三项检查通过")
            print("  注意：此脚本未调用 IK；需单独确认 pulse 非空且实际 pitch 与目标一致后，才可考虑真机")

        if have_endpoint:
            print(f"  => set_pose_target([{pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}], "
                  f"pitch={r['pitch_deg']:.1f})  然后 2号舵机转 yaw")
        print()

    if not have_endpoint:
        print("下一步: 真机上调 /kinematics/get_current_pose (FK) 拿 endpoint,"
              " 用 --endpoint-pose x y z qw qx qy qz 重跑, 才得到基座系可执行指令。")
    print("\033[1;33m注意: pitch/yaw 的符号约定依赖 IK(.so 内部), 首次真机执行请在"
          "低速/可急停下验证方向, 确认无误再提速。\033[0m")


if __name__ == "__main__":
    main()
