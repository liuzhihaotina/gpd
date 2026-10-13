#!/usr/bin/env python3
"""开发机入口：自动进入 ArmPiUltra 容器执行动态 IK 扫描。

开发机执行本文件即可。脚本自动完成：
  1. SSH 到配置的机器人；
  2. 通过 docker exec 进入 ArmPiUltra /bin/zsh；
  3. 将本文件复制到容器临时目录；
  4. 在容器 ubuntu 用户环境执行只读 IK 扫描；
  5. 把终端输出和 CSV 结果保存回开发机。

本文件任何模式都不会发布 /servo_controller。
"""

import base64
import os
import subprocess
import sys
from pathlib import Path


CONTAINER = "ArmPiUltra"
REMOTE_SCRIPT = "/tmp/scan_dynamic_ik.py"
REMOTE_CSV = "/tmp/scan_dynamic_ik_2026-10-03.csv"
LOCAL_DIR = Path(__file__).resolve().parent
LOCAL_LOG = LOCAL_DIR / "scan_dynamic_ik_2026-10-03.log"
LOCAL_CSV = LOCAL_DIR / "scan_dynamic_ik_2026-10-03.csv"
CSV_BEGIN = "__SCAN_CSV_BEGIN__"
CSV_END = "__SCAN_CSV_END__"


def run_from_development_machine():
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    if not shutil_which("sshpass"):
        print("错误：开发机找不到 sshpass。安装后重试：sudo apt install sshpass", file=sys.stderr)
        return 127

    source = Path(__file__).read_bytes()
    payload = base64.b64encode(source).decode("ascii")
    password = ARM_SSH_PASSWORD

    # base64 只含 shell 安全字符。远端 zsh 负责 source ROS 和执行容器内脚本。
    remote_command = (
        f"docker exec -i -u ubuntu -w /home/ubuntu {CONTAINER} /bin/zsh -lc "
        f"'export ROS_DOMAIN_ID=100; export need_compile=False; "
        f"export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        f"source /opt/ros/humble/setup.zsh; "
        f"source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE_SCRIPT}; "
        f"SCAN_DYNAMIC_INNER=1 python3 {REMOTE_SCRIPT} {REMOTE_CSV}; "
        f"rc=$?; printf " + repr(CSV_BEGIN) + "; "
        f"if [ -f {REMOTE_CSV} ]; then base64 {REMOTE_CSV}; fi; "
        f"printf " + repr(CSV_END) + "; exit $rc'"
    )

    command = [
        "sshpass", "-e", "ssh",
        "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10",
        ROBOT_SSH_TARGET,
        remote_command,
    ]
    env = os.environ.copy()
    env["SSHPASS"] = password

    print(f"SSH: {ROBOT_SSH_TARGET}")
    print(f"容器: {CONTAINER} (ubuntu, /bin/zsh)")
    print("模式: read-only IK；不会发布 /servo_controller")
    print("开始扫描……", flush=True)
    output_lines = []
    with subprocess.Popen(
        command,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    ) as process:
        assert process.stdout is not None
        for line in process.stdout:
            print(line, end="", flush=True)
            output_lines.append(line)
        returncode = process.wait()
    combined = "".join(output_lines)

    # 保存完整远端输出，方便原样放入 2026-10-03.md 的 human 块。
    LOCAL_LOG.write_text(combined, encoding="utf-8")
    print(f"\n完整日志已保存：{LOCAL_LOG}")

    csv_text = extract_csv(combined)
    if csv_text is not None:
        LOCAL_CSV.write_text(csv_text, encoding="utf-8")
        print(f"CSV 已保存：{LOCAL_CSV}")
    else:
        print("警告：未收到 CSV 标记；请检查完整日志。", file=sys.stderr)

    if returncode:
        print(f"扫描进程返回码：{returncode}。已保存部分结果（如有）。", file=sys.stderr)
    return returncode


def extract_csv(stdout):
    start = stdout.find(CSV_BEGIN)
    if start < 0:
        return None
    start += len(CSV_BEGIN)
    end = stdout.find(CSV_END, start)
    if end < 0:
        return None
    encoded = "".join(stdout[start:end].split())
    if not encoded:
        return ""
    try:
        return base64.b64decode(encoded).decode("utf-8")
    except (ValueError, UnicodeDecodeError) as exc:
        print(f"CSV 解码失败：{exc}", file=sys.stderr)
        return None


def shutil_which(command):
    # 避免额外依赖；等价于 shutil.which。
    for directory in os.environ.get("PATH", "").split(os.pathsep):
        candidate = Path(directory) / command
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    return None


if __name__ == "__main__" and os.environ.get("SCAN_DYNAMIC_INNER") != "1":
    raise SystemExit(run_from_development_machine())


# ======================== 容器内只读扫描模式 ========================
# 通过 SCAN_DYNAMIC_INNER=1 进入。以下代码不会发布任何舵机消息。

import csv
import sys as _sys
import time
from pathlib import Path as _Path

import rclpy
from kinematics_msgs.srv import SetRobotPose

RAW = (0.252647, 0.024376, 0.117025)
APPROACH = (0.272942, -0.091747, -0.957645)
DEPTHS = (0.000, 0.040, 0.050, 0.060, 0.070, 0.080)
PITCHES = (30.0, 40.0, 45.0, 50.0, 54.0, 57.0, 60.0, 63.0, 66.0)
SERVICE = "/kinematics/set_pose_target"
SERVICE_WAIT_SEC = 3.0
RESPONSE_WAIT_SEC = 10.0
RETRY_COUNT = 1
PAUSE_SEC = 0.25


def scan_inner():
    output = _Path(_sys.argv[1]) if len(_sys.argv) > 1 else _Path(
        "/tmp/scan_dynamic_ik_2026-10-03.csv"
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("scan_dynamic_ik_read_only")
    client = node.create_client(SetRobotPose, SERVICE)
    fields = [
        "depth_m", "x", "y", "z", "requested_pitch", "status",
        "pulse", "rpy", "min_variation", "error",
    ]
    rows = []
    total = len(DEPTHS) * len(PITCHES)
    count = 0
    try:
        print("READ-ONLY IK scan", flush=True)
        print("service:", SERVICE, flush=True)
        print("output:", output, flush=True)
        print("total requests:", total, flush=True)
        print("No /servo_controller messages will be published.", flush=True)
        print(flush=True)
        for depth in DEPTHS:
            x = RAW[0] + depth * APPROACH[0]
            y = RAW[1] + depth * APPROACH[1]
            z = RAW[2] + depth * APPROACH[2]
            print(
                f"========== depth={depth:.3f} target=[{x:.6f}, {y:.6f}, {z:.6f}] =========="
                , flush=True,
            )
            for pitch in PITCHES:
                count += 1
                row = {
                    "depth_m": f"{depth:.3f}", "x": f"{x:.6f}",
                    "y": f"{y:.6f}", "z": f"{z:.6f}",
                    "requested_pitch": f"{pitch:.1f}", "status": "",
                    "pulse": "", "rpy": "", "min_variation": "", "error": "",
                }
                request = SetRobotPose.Request()
                request.position = [float(x), float(y), float(z)]
                request.pitch = float(pitch)
                request.pitch_range = [float(pitch), float(pitch)]
                request.resolution = 0.2
                request.duration = 2.0
                response = None
                error = ""
                for attempt in range(RETRY_COUNT + 1):
                    if not client.wait_for_service(timeout_sec=SERVICE_WAIT_SEC):
                        error = f"service unavailable after {SERVICE_WAIT_SEC:.1f}s"
                        continue
                    future = client.call_async(request)
                    rclpy.spin_until_future_complete(
                        node, future, timeout_sec=RESPONSE_WAIT_SEC
                    )
                    if future.done():
                        try:
                            response = future.result()
                        except Exception as exc:  # noqa: BLE001
                            error = f"service exception: {exc}"
                        break
                    error = f"response timeout after {RESPONSE_WAIT_SEC:.1f}s"
                    future.cancel()
                    if attempt < RETRY_COUNT:
                        time.sleep(0.5)
                if response is None:
                    row["status"] = "TIMEOUT_OR_SERVICE_ERROR"
                    row["error"] = error
                    print(
                        f"[{count:02d}/{total}] depth={depth:.3f} pitch={pitch:.1f} "
                        f"=> {row['status']}: {error}", flush=True,
                    )
                else:
                    pulse = list(response.pulse)
                    rpy = list(response.rpy)
                    row["pulse"] = "[" + ",".join(str(int(v)) for v in pulse) + "]"
                    row["rpy"] = "[" + ",".join(f"{float(v):.3f}" for v in rpy) + "]"
                    row["min_variation"] = f"{float(response.min_variation):.1f}"
                    row["status"] = "IK" if len(pulse) == 5 else "NO_IK"
                    print(
                        f"[{count:02d}/{total}] depth={depth:.3f} pitch={pitch:.1f} "
                        f"=> {row['status']} pulse={row['pulse']} rpy={row['rpy']}",
                        flush=True,
                    )
                rows.append(row)
                time.sleep(PAUSE_SEC)
            print(flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted by user; writing partial results.", file=sys.stderr)
    finally:
        with output.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        node.destroy_node()
        rclpy.shutdown()
    ik_count = sum(row["status"] == "IK" for row in rows)
    no_count = sum(row["status"] == "NO_IK" for row in rows)
    err_count = len(rows) - ik_count - no_count
    print(f"\nWrote {len(rows)}/{total} rows to {output}", flush=True)
    print(f"summary: IK={ik_count} NO_IK={no_count} errors/timeouts={err_count}", flush=True)
    print("Safety: no servo command was sent.", flush=True)
    return 0 if not err_count else 2


if __name__ == "__main__":
    raise SystemExit(scan_inner())
