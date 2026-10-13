#!/usr/bin/env python3
"""只读：扫描最新TCP实验中心参考点的垂直路径严格IK。

中心参考来自本轮同木块/同摆位实验：
  center FK=[0.263343,0.045677,0.026297], pitch=40°, ID2=559.
扫描中心上方0/10/20/30/50/80mm，pitch=40/45°。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import csv
import os
import re
import subprocess
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REMOTE = "/tmp/scan_calibrated_center_vertical_path.py"
LOG = SCRIPT_DIR / "scan_calibrated_center_vertical_path.log"
CSV_OUT = SCRIPT_DIR / "scan_calibrated_center_vertical_path.csv"
CENTER = [0.263343, 0.045677, 0.026297]
Z_OFFSETS_MM = (0, 10, 20, 30, 50, 80)
PITCHES = (40.0, 45.0)

if os.environ.get("CENTER_PATH_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"CENTER_PATH_INNER=1 python3 {REMOTE}; "
        "rc=$?; if [ -f /tmp/scan_calibrated_center_vertical_path.csv ]; then printf __CSV_BEGIN__; "
        "base64 /tmp/scan_calibrated_center_vertical_path.csv; printf __CSV_END__; fi; exit $rc'"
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


def call_ik(target, pitch):
    request = ("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
               "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 2.0}"
               % (*target, pitch, pitch, pitch))
    result = subprocess.run(["timeout", "20", "ros2", "service", "call",
                             "/kinematics/set_pose_target",
                             "kinematics_msgs/srv/SetRobotPose", request],
                            capture_output=True, text=True)
    output = result.stdout + "\n" + result.stderr
    pm = re.search(r"pulse=\[([^\]]*)\]", output, re.S)
    rm = re.search(r"rpy=\[([^\]]*)\]", output, re.S)
    if not pm or not rm:
        return [], [], "REJECT"
    pulse = [int(float(v.strip())) for v in pm.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in rm.group(1).split(",") if v.strip()]
    ok = len(pulse) == 5 and len(rpy) >= 2 and abs(rpy[1] - pitch) <= 1
    return pulse, rpy, "IK_OK" if ok else "PITCH_REJECT"


def main():
    print("READ-ONLY calibrated center vertical path scan")
    print("No /servo_controller message will be published.")
    print("center reference:", CENTER)
    print("ID2 direction is not applied here; returned ID2 is preserved for diagnostics.")
    rows = []
    for offset_mm in Z_OFFSETS_MM:
        target = [CENTER[0], CENTER[1], CENTER[2] + offset_mm / 1000.0]
        for pitch in PITCHES:
            pulse, rpy, status = call_ik(target, pitch)
            print(f"offset={offset_mm:02d}mm target={[round(v,6) for v in target]} "
                  f"pitch={pitch:.0f} {status} pulse={pulse} rpy={rpy}", flush=True)
            rows.append([offset_mm, *target, pitch, status, pulse, rpy])
    with open("/tmp/scan_calibrated_center_vertical_path.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["offset_mm", "x", "y", "z", "pitch", "status", "pulse", "rpy"])
        writer.writerows(rows)
    print("Safety: no servo command was sent.")


if __name__ == "__main__":
    main()
