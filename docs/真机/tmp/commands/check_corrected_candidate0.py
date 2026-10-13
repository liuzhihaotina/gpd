#!/usr/bin/env python3
"""只读检查：按现场偏差修正 candidate 0 的 pregrasp/grasp 目标。

现场观测：夹爪相对木块后方约20mm、右方约30mm。
坐标约定已验证：+X=前、+Y=左。
因此修正：dx=+20mm、dy=+30mm、dz=0。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import os
import re
import subprocess
import sys
from pathlib import Path

REMOTE = "/tmp/check_corrected_candidate0.py"
LOG = Path(__file__).resolve().parent / "check_corrected_candidate0.log"
DX, DY, DZ = 0.020, 0.030, 0.0
PITCH = 50.0
ID2 = 440

if os.environ.get("CORRECTED_C0_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"CORRECTED_C0_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("只检查修正后IK；不会移动机械臂。", flush=True)
    lines = []
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        rc = proc.wait()
    LOG.write_text("".join(lines), encoding="utf-8")
    print(f"日志：{LOG}")
    raise SystemExit(rc)


def call_ik(position):
    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
        % (*position, PITCH, PITCH, PITCH)
    )
    result = subprocess.run(
        ["timeout", "20", "ros2", "service", "call", "/kinematics/set_pose_target",
         "kinematics_msgs/srv/SetRobotPose", request],
        capture_output=True, text=True, check=False,
    )
    output = result.stdout + "\n" + result.stderr
    match = re.search(r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]", output, re.S)
    if result.returncode != 0 or not match:
        return None, output[-2500:]
    pulse = [int(float(v.strip())) for v in match.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in match.group(2).split(",") if v.strip()]
    return (pulse, rpy), output[-2500:]


def main():
    # Previous uncorrected model from final offline report.
    old_pre = [0.234309, 0.017850, 0.112423]
    old_grasp = [0.242498, 0.015098, 0.083694]
    targets = {
        "corrected_pregrasp": [old_pre[0] + DX, old_pre[1] + DY, old_pre[2] + DZ],
        "corrected_grasp": [old_grasp[0] + DX, old_grasp[1] + DY, old_grasp[2] + DZ],
    }
    print("READ-ONLY corrected candidate 0 IK check")
    print("现场修正：+X=+20mm（前），+Y=+30mm（左），Z不变")
    print(f"建议ID2={ID2}；只打印，不发送")
    for name, position in targets.items():
        print(f"{name}: target={[round(v, 6) for v in position]}")
        result, detail = call_ik(position)
        if result is None:
            print(f"  IK_ERROR:\n{detail}")
            continue
        pulse, rpy = result
        status = "IK_OK" if len(pulse) == 5 and len(rpy) >= 2 and abs(rpy[1] - PITCH) <= 1.0 else "IK_REJECT"
        print(f"  {status} pulse(ID6,5,4,3,2)={pulse} rpy={rpy}")
        print(f"  final ID2 override suggestion={ID2} (not sent)")
    print("Safety: no servo command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
