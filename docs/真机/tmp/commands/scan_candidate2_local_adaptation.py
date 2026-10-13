#!/usr/bin/env python3
"""只读：candidate 2 场景局部经验修正与严格 IK 可达性报告。

经验差值来自同一红木块、同一摆位的已成功抓取：
  raw candidate base ~= [0.262647, 0.033376, 0.048025]
  successful final FK ~= [0.262667, 0.042166, 0.012916]

该差值仅作本次实验对照，不写手眼矩阵，不作为通用 TCP 偏移。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import csv
import os
import re
import subprocess
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REMOTE = "/tmp/scan_candidate2_local_adaptation.py"
LOG = SCRIPT_DIR / "scan_candidate2_local_adaptation.log"
CSV_OUT = SCRIPT_DIR / "scan_candidate2_local_adaptation.csv"
RAW = [0.262647, 0.033376, 0.048025]
SUCCESS = [0.262667, 0.042166, 0.012916]
PITCHES = (40.0, 45.0, 50.0, 54.0, 57.0)
Z_OFFSETS = (0.0, 0.010, 0.020, 0.030)

if os.environ.get("LOCAL_ADAPT_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"LOCAL_ADAPT_INNER=1 python3 {REMOTE}; "
        "rc=$?; if [ -f /tmp/scan_candidate2_local_adaptation.csv ]; then printf __CSV_BEGIN__; "
        "base64 /tmp/scan_candidate2_local_adaptation.csv; printf __CSV_END__; fi; exit $rc'"
    )
    env = os.environ.copy(); env["SSHPASS"] = ARM_SSH_PASSWORD
    command = ["sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    lines = []
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True); lines.append(line)
        rc = proc.wait()
    text = "".join(lines); LOG.write_text(text, encoding="utf-8")
    a = text.find("__CSV_BEGIN__") + len("__CSV_BEGIN__")
    b = text.find("__CSV_END__", a)
    if a >= len("__CSV_BEGIN__") and b > a:
        import base64 as b64
        CSV_OUT.write_bytes(b64.b64decode("".join(text[a:b].split())))
        print(f"CSV：{CSV_OUT}")
    print(f"日志：{LOG}")
    raise SystemExit(rc)


def call_ik(x, y, z, pitch):
    request = ("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
               "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 2.0}"
               % (x, y, z, pitch, pitch, pitch))
    result = subprocess.run(["timeout", "20", "ros2", "service", "call",
                             "/kinematics/set_pose_target",
                             "kinematics_msgs/srv/SetRobotPose", request],
                            capture_output=True, text=True)
    out = result.stdout + "\n" + result.stderr
    pm = re.search(r"pulse=\[([^\]]*)\]", out, re.S)
    rm = re.search(r"rpy=\[([^\]]*)\]", out, re.S)
    if not pm or not rm:
        return [], [], "REJECT"
    pulse = [int(float(v.strip())) for v in pm.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in rm.group(1).split(",") if v.strip()]
    ok = len(pulse) == 5 and len(rpy) >= 2 and abs(rpy[1] - pitch) <= 1.0
    return pulse, rpy, "IK_OK" if ok else "PITCH_REJECT"


def main():
    delta = [SUCCESS[i] - RAW[i] for i in range(3)]
    corrected = [RAW[i] + delta[i] for i in range(3)]
    print("READ-ONLY candidate 2 local adaptation report")
    print("No /servo_controller message will be published.")
    print("raw candidate base:", [round(v, 6) for v in RAW])
    print("successful final FK:", [round(v, 6) for v in SUCCESS])
    print("scene-local delta (diagnostic only):", [round(v, 6) for v in delta])
    print("corrected comparison target:", [round(v, 6) for v in corrected])
    print("direction overlay candidate 2: ID2≈440 from prior FK/binormal method")

    rows = []
    for z_offset in Z_OFFSETS:
        target = [corrected[0], corrected[1], corrected[2] + z_offset]
        for pitch in PITCHES:
            pulse, rpy, status = call_ik(*target, pitch)
            print(f"z_offset={z_offset*1000:.0f}mm target={[round(v,6) for v in target]} "
                  f"pitch={pitch:.0f} {status} pulse={pulse} rpy={rpy}", flush=True)
            rows.append([z_offset, *target, pitch, status, pulse, rpy])
    with open("/tmp/scan_candidate2_local_adaptation.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["z_offset_m", "x", "y", "z", "pitch", "status", "pulse", "rpy"])
        writer.writerows(rows)
    print("Safety: no servo command was sent.")


if __name__ == "__main__":
    main()
