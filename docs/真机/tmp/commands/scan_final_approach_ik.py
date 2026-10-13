#!/usr/bin/env python3
"""只读：检查当前居中位置向下 5/3/2mm 的严格 IK。

当前实际 FK：[0.262107, 0.053422, 0.039543]
当前最低点距木块顶面约10mm。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import os
import re
import subprocess
from pathlib import Path

REMOTE = "/tmp/scan_final_approach_ik.py"
LOG = Path(__file__).resolve().parent / "scan_final_approach_ik.log"

if os.environ.get("FINAL_APPROACH_SCAN_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"FINAL_APPROACH_SCAN_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    lines = []
    with subprocess.Popen(
        command, env=env, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, bufsize=1,
    ) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        rc = proc.wait()
    LOG.write_text("".join(lines), encoding="utf-8")
    print(f"日志：{LOG}")
    raise SystemExit(rc)

X = 0.262107
Y = 0.053422
Z = 0.039543
PITCHES = (40.0, 45.0)
LIFTS_DOWN_MM = (5.0, 3.0, 2.0)


def main():
    print("READ-ONLY final approach IK scan")
    print("No /servo_controller message will be published.")
    for down_mm in LIFTS_DOWN_MM:
        z = Z - down_mm / 1000.0
        for pitch in PITCHES:
            request = (
                "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
                "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
                % (X, Y, z, pitch, pitch, pitch)
            )
            result = subprocess.run(
                [
                    "timeout", "20", "ros2", "service", "call",
                    "/kinematics/set_pose_target",
                    "kinematics_msgs/srv/SetRobotPose", request,
                ],
                capture_output=True,
                text=True,
            )
            output = result.stdout + "\n" + result.stderr
            match = re.search(
                r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]",
                output,
                re.S,
            )
            if not match:
                print(
                    f"down={down_mm:.0f}mm z={z:.6f} "
                    f"pitch={pitch:.0f} NO_IK_OR_ERROR",
                    flush=True,
                )
                continue
            pulse = [
                int(float(value.strip()))
                for value in match.group(1).split(",")
                if value.strip()
            ]
            rpy = [
                float(value.strip())
                for value in match.group(2).split(",")
                if value.strip()
            ]
            ok = len(pulse) == 5 and len(rpy) >= 2 and abs(rpy[1] - pitch) <= 1
            status = "IK_OK" if ok else "IK_REJECT"
            print(
                f"down={down_mm:.0f}mm z={z:.6f} pitch={pitch:.0f} "
                f"{status} pulse={pulse} rpy={rpy}",
                flush=True,
            )
    print("Safety: no servo command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
