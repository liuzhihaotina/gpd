#!/usr/bin/env python3
"""全流程自动抓取脚本

从点云采集到手臂执行，一键完成：
  1. 触发点云采集（通过 ROS2 service 或复用已有 PCD）
  2. 分割物体（调用 segment_object.py）
  3. GPD 检测（调用 run_grasp.sh）
  4. 坐标转换 + IK（调用 gpd_pose_to_arm.py + ROS2 IK service）
  5. 发送脉冲控制手臂
  6. 闭合夹爪

依赖: ROS2 运行中，peripherals/kinematics 服务可用

用法:
  # 采集新点云并抓取
  python3 auto_grasp.py --capture
  
  # 用最新点云抓取（跳过采集）
  python3 auto_grasp.py
  
  # 指定点云文件
  python3 auto_grasp.py --pcd /path/to/cloud.pcd
  
  # 选择第 N 个候选抓取（默认 0=最优）
  python3 auto_grasp.py --grasp-index 1
  
  # 试运行（只算 IK，不发脉冲）
  python3 auto_grasp.py --dry-run
"""
import sys
import subprocess
import argparse
import shlex
import time
from pathlib import Path
import json

# ROS2 环境检查
try:
    result = subprocess.run(['ros2', 'node', 'list'], 
                          capture_output=True, timeout=3)
    if result.returncode != 0:
        print("错误: ROS2 环境未运行或 peripherals 节点未启动")
        print("请先启动相机和 kinematics 服务")
        sys.exit(1)
except Exception as e:
    print(f"错误: 无法连接 ROS2 ({e})")
    sys.exit(1)


def run_cmd(cmd, cwd=None, check=True, timeout=120):
    """执行 shell 命令，返回 (returncode, stdout, stderr)"""
    print(f"\n[CMD] {cmd}")
    result = subprocess.run(cmd, shell=True, cwd=cwd, 
                          capture_output=True, text=True, 
                          timeout=timeout)
    if check and result.returncode != 0:
        print(f"[错误] 命令失败: {cmd}")
        print(result.stderr)
        sys.exit(result.returncode)
    return result.returncode, result.stdout, result.stderr


def find_latest_pcd(base_dir):
    """找最新的点云文件（排除 _raw.pcd）"""
    pcds = sorted([f for f in Path(base_dir).glob("*.pcd") 
                   if not f.name.endswith("_raw.pcd")],
                  key=lambda x: x.stat().st_mtime, reverse=True)
    if not pcds:
        print(f"错误: {base_dir} 下没有点云文件")
        sys.exit(1)
    return str(pcds[0])


def capture_pointcloud(output_dir, timeout=3):
    """自动触发点云采集（同步执行 ROS2 launch，timeout 自动结束）"""
    print("\n=== 1/6 采集点云 ===")
    
    # 记录采集前的文件数
    before = set(Path(output_dir).glob("*.pcd"))
    
    # 前台同步执行采集（timeout 自动终止，无需后台 &）
    # save_every_frame=true：自动保存每一帧，采满 timeout 秒后 timeout 命令会杀进程
    cmd = [
        "bash", "-c",
        f"source /opt/ros/humble/setup.bash && "
        f"source ~/ros2_ws/install/setup.bash && "
        f"source {shlex.quote(str(Path(output_dir).parents[1] / 'deptrum_ws/install/local_setup.bash'))} && "
        f"timeout {timeout} ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py "
        f"topic_name:=/depth_cam/depth_registered/points "
        f"image_topic:=/depth_cam/rgb/image_raw "
        f"output_dir:={shlex.quote(str(output_dir))} "
        f"save_every_frame:=true"
    ]
    
    print(f"采集点云（{timeout}秒，约 {timeout*10} 帧）...")
    result = subprocess.run(cmd, capture_output=True, text=True)
    
    # timeout 命令返回 124 表示正常超时，这是预期行为
    if result.returncode not in (0, 124):
        print(f"警告: 采集进程异常退出 (code {result.returncode})")
        if result.stderr:
            print(f"stderr: {result.stderr[-500:]}")  # 只打印尾部
    
    # 等待文件系统同步
    time.sleep(0.5)
    
    # 找最新的文件
    after = set(Path(output_dir).glob("*.pcd"))
    new_files = [f for f in (after - before) if not f.name.endswith("_raw.pcd")]
    
    if new_files:
        latest = max(new_files, key=lambda x: x.stat().st_mtime)
        n = len(new_files)
        print(f"采集完成: {latest.name} (+{n} 帧)")
        return str(latest)
    else:
        print("警告: 未检测到新点云文件，使用最新的")
        return find_latest_pcd(output_dir)


def segment_and_detect(pcd_path, gpd_base_dir, max_retries=5):
    """分割物体 + GPD 检测，失败时重试（GPD 有随机性）"""
    print("\n=== 2/6 分割物体 ===")
    _, stdout, _ = run_cmd(
        f"python3 aurora930_ros2_pcd_bridge/segment_object.py {pcd_path}",
        cwd=gpd_base_dir
    )
    
    # 提取 CHOSEN OBJECT
    for line in stdout.split('\n'):
        if 'CHOSEN OBJECT' in line:
            print(line)
        if line.strip().startswith('n=') and 'center=' in line:
            print(f"  {line.strip()}")
    
    grasps_csv = Path(gpd_base_dir) / "gpd_screenshots" / "grasps.csv"
    
    for attempt in range(1, max_retries + 1):
        print(f"\n=== 3/6 GPD 抓取检测（尝试 {attempt}/{max_retries}）===")
        # check=False: GPD 出 0 抓取时脚本返回非 0，这里要靠重试而不是直接退出
        _, stdout, _ = run_cmd(
            f"./aurora930_ros2_pcd_bridge/run_grasp.sh --pcd {pcd_path} --num 5",
            cwd=gpd_base_dir,
            check=False,
            timeout=180
        )
        
        # 提取检测数量
        for line in stdout.split('\n'):
            if '检测到' in line and '个抓取' in line:
                print(f"  {line.strip()}")
                break
        
        if not grasps_csv.exists():
            print(f"  GPD 未生成 CSV，重试...")
            continue
        
        # 快速检查是否有可执行候选（检查前3个）
        import csv
        try:
            with open(grasps_csv) as f:
                reader = csv.DictReader(f)
                grasps = list(reader)
                if len(grasps) >= 3:
                    print(f"  生成了 {len(grasps)} 个候选，继续验证...")
                    return str(grasps_csv)
                else:
                    print(f"  候选数 {len(grasps)} < 3，重试...")
        except Exception as e:
            print(f"  读取 CSV 失败: {e}，重试...")
            continue
    
    print(f"\n警告: {max_retries} 次尝试后仍未找到足够候选，使用最后一次结果")
    return str(grasps_csv)


def transform_and_ik(grasps_csv, grasp_index, camera_info_yaml, 
                     endpoint_pose, gpd_base_dir, dry_run=False):
    """坐标转换 + IK 求解"""
    print(f"\n=== 4/6 坐标转换（选择候选 #{grasp_index}）===")
    
    ep_str = " ".join(map(str, endpoint_pose))
    cmd = (
        f"python3 {shlex.quote(gpd_base_dir)}/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py "
        f"{grasps_csv} "
        f"--camera-info {camera_info_yaml} "
        f"--endpoint-pose {ep_str} "
        f"--index {grasp_index} "
        f"--max-yaw 120.0"  # 放宽 yaw 限制，适应木块朝向变化
    )
    
    _, stdout, stderr = run_cmd(cmd, check=False)
    
    # 解析输出
    base_pos = None
    pitch = None
    yaw = None
    executable = False
    
    for line in stdout.split('\n'):
        if 'base(基座系) 位置' in line:
            # 提取 x=... y=... z=...
            import re
            m = re.search(r'x=([\d\.\-]+)\s+y=([\d\.\-]+)\s+z=([\d\.\-]+)', line)
            if m:
                base_pos = [float(m.group(1)), float(m.group(2)), float(m.group(3))]
                print(f"  目标位置: x={base_pos[0]:.4f} y={base_pos[1]:.4f} z={base_pos[2]:.4f}")
        
        if 'pitch =' in line:
            import re
            m = re.search(r'pitch = ([\d\.\-]+)', line)
            if m:
                pitch = float(m.group(1))
                print(f"  俯仰角: {pitch:.1f}°")
        
        if 'yaw' in line and '=' in line:
            import re
            m = re.search(r'yaw\s+=\s+([\d\.\-]+)', line)
            if m:
                yaw = float(m.group(1))
                print(f"  方位角: {yaw:.1f}°")
        
        if '[可执行]' in line:
            executable = True
            print(f"  ✓ 可执行性检查通过")
        
        if '[不可执行]' in line:
            print(f"  ✗ 不可执行: {line.strip()}")
    
    if not executable:
        print("\n当前候选不可执行，尝试其他候选或手动调整木块朝向")
        if not dry_run:
            print("使用 --grasp-index 1/2/3 试其他候选，或 --dry-run 只看结果")
            sys.exit(1)
        else:
            return None
    
    if base_pos is None or pitch is None:
        print("错误: 未能解析位置/pitch")
        sys.exit(1)
    
    # 调用 IK
    print("\n=== 5/6 IK 求解 ===")
    ik_cmd = (
        f"ros2 service call /kinematics/set_pose_target "
        f"kinematics_msgs/srv/SetRobotPose "
        f"\"{{position: {base_pos}, pitch: {pitch}, "
        f"pitch_range: [-90.0, 90.0], resolution: 1.0, duration: 3.0}}\""
    )
    
    _, stdout, _ = run_cmd(ik_cmd, check=False, timeout=10)
    
    # 解析 IK 结果
    pulse = None
    for line in stdout.split('\n'):
        if 'pulse=' in line:
            import re
            m = re.search(r'pulse=\[([^\]]+)\]', line)
            if m:
                pulse = [int(float(x.strip())) for x in m.group(1).split(',')]
                print(f"  IK 解: {pulse}")
                break
    
    if pulse is None:
        print("错误: IK 求解失败")
        sys.exit(1)
    
    return {'position': base_pos, 'pitch': pitch, 'yaw': yaw, 'pulse': pulse}


def execute_grasp(ik_result, dry_run=False, gripper_close_pulse=550):
    """发送脉冲控制手臂 + 闭合夹爪"""
    pulse = ik_result['pulse']
    
    if dry_run:
        print("\n=== 试运行模式，跳过执行 ===")
        print(f"实际执行时会发送: {pulse}")
        return
    
    print("\n=== 6/6 执行抓取 ===")
    
    # 发送脉冲（IK 返回 5 个值对应 s6,s5,s4,s3,s2，不含 s1 夹爪）
    servo_ids = [6, 5, 4, 3, 2]
    pulse_msg = ", ".join([f"{{id: {servo_ids[i]}, position: {p}}}" 
                          for i, p in enumerate(pulse)])
    cmd = (
        f"ros2 topic pub --once /servo_controller "
        f"servo_controller_msgs/msg/ServosPosition "
        f"\"{{duration: 3.0, position_unit: pulse, position: [{pulse_msg}]}}\""
    )
    
    print("移动到目标位置...")
    run_cmd(cmd, timeout=10)
    
    # 等待手臂到位
    time.sleep(3.5)
    
    # 闭合夹爪
    print("闭合夹爪...")
    run_cmd(
        "ros2 topic pub --once /servo_controller "
        "servo_controller_msgs/msg/ServosPosition "
        f"\"{{duration: 1.0, position_unit: pulse, position: [{{id: 1, position: {int(gripper_close_pulse)}}}]}}\"",
        timeout=5
    )
    
    time.sleep(1.5)
    
    # 回到 home
    print("回到 home 位置...")
    run_cmd(
        "ros2 topic pub --once /servo_controller "
        "servo_controller_msgs/msg/ServosPosition "
        "\"{duration: 2.0, position_unit: pulse, position: ["
        "{id: 6, position: 500}, {id: 5, position: 600}, {id: 4, position: 825}, "
        "{id: 3, position: 110}, {id: 2, position: 500}]}\"",
        timeout=5
    )
    
    time.sleep(2.5)
    
    # 松开夹爪
    print("松开夹爪...")
    run_cmd(
        "ros2 topic pub --once /servo_controller "
        "servo_controller_msgs/msg/ServosPosition "
        "\"{duration: 1.0, position_unit: pulse, position: [{id: 1, position: 300}]}\"",
        timeout=5
    )
    
    time.sleep(1.5)
    print("\n✓ 抓取完成")


def main():
    ap = argparse.ArgumentParser(description="全流程自动抓取")
    ap.add_argument("--capture", action="store_true", 
                   help="触发新点云采集（需手动按空格）")
    ap.add_argument("--pcd", help="指定点云文件（跳过采集和 GPD）")
    ap.add_argument("--grasp-index", type=int, default=-1, 
                   help="选择第 N 个候选抓取（默认 -1=自动遍历找可执行的）")
    ap.add_argument("--dry-run", action="store_true", 
                   help="试运行（只计算，不发脉冲）")
    ap.add_argument("--gpd-base", default=Path(__file__).resolve().parents[1],
                   help="GPD 子项目根目录（默认 tools/gpd）")
    ap.add_argument("--camera-info", 
                   default="/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml",
                   help="手眼矩阵配置文件")
    ap.add_argument("--endpoint-pose", nargs=7, type=float,
                   default=[0.131, 0.0, 0.102, 0.876, 0.0, 0.482, 0.0],
                   help="末端姿态 (x y z qw qx qy qz)")
    ap.add_argument("--gripper-close-pulse", type=int, default=550,
                    help="夹爪闭合 pulse；默认550（本次木块真机实测）")
    args = ap.parse_args()
    
    gpd_base = Path(args.gpd_base).expanduser().resolve()
    if not gpd_base.exists():
        print(f"错误: GPD 目录不存在: {gpd_base}")
        sys.exit(1)
    
    pcd_dir = gpd_base / "aurora930_ros2_pcd_bridge" / "pcd"
    pcd_dir.mkdir(parents=True, exist_ok=True)
    
    # 1. 获取点云
    if args.pcd:
        pcd_path = args.pcd
        print(f"使用指定点云: {pcd_path}")
    elif args.capture:
        pcd_path = capture_pointcloud(str(pcd_dir))
    else:
        pcd_path = find_latest_pcd(str(pcd_dir))
        print(f"\n使用最新点云: {pcd_path}")
    
    # 2-3. 分割 + GPD，重试直到找到可执行候选
    max_gpd_retries = 10
    ik_result = None
    
    for gpd_attempt in range(1, max_gpd_retries + 1):
        print(f"\n{'='*60}")
        print(f"GPD 尝试 {gpd_attempt}/{max_gpd_retries}")
        print(f"{'='*60}")
        
        grasps_csv = segment_and_detect(pcd_path, str(gpd_base))
        
        # 4-5. 转换 + IK（如果指定 index，只试一个；否则遍历找可执行的）
        if args.grasp_index >= 0:
            # 用户指定了候选
            ik_result = transform_and_ik(grasps_csv, args.grasp_index, 
                                         args.camera_info, args.endpoint_pose,
                                         str(gpd_base), args.dry_run)
            if ik_result is not None:
                break
        else:
            # 自动遍历候选（--grasp-index -1 触发）
            print("\n自动遍历候选，寻找可执行的抓取...")
            for idx in range(5):
                print(f"\n--- 尝试候选 #{idx} ---")
                result = transform_and_ik(grasps_csv, idx, 
                                         args.camera_info, args.endpoint_pose,
                                         str(gpd_base), True)  # 强制 dry_run
                if result is not None:
                    print(f"\n✓ 找到可执行候选 #{idx}")
                    ik_result = result
                    break
            
            if ik_result is not None:
                break
        
        if gpd_attempt < max_gpd_retries:
            print(f"\n当前批次 5 个候选全不可执行，重跑 GPD...")
        else:
            print(f"\n错误: {max_gpd_retries} 次 GPD 尝试后仍未找到可执行候选")
            print("可能原因：木块朝向/位置不适合当前机械臂构型")
            return
    
    # 6. 执行
    execute_grasp(ik_result, args.dry_run, args.gripper_close_pulse)


if __name__ == '__main__':
    main()
