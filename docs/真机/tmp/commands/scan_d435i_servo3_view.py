#!/usr/bin/env python3
"""Supervised small ID3 camera-view scan with local D435i audits.

Changes only ID3. ID1 stays open, ID2 stays at 500. No grasp stages.
The ArmPi command is sent through command_config SSH target; camera audit runs
locally in this container. Aurora930 is not started.
"""
import argparse
import base64
import json
import os
import subprocess
import sys
import time
from pathlib import Path

COMMAND_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(COMMAND_DIR))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}


def arm_script(target_id3: int, expected_id3: int) -> str:
    return f'''import time
import rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
rclpy.init()
node = rclpy.create_node("d435i_id3_view_scan")
pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
states = {{}}
def cb(msg):
    for s in msg.servo_state:
        states[int(s.id)] = int(s.position)
node.create_subscription(ServoStateList, "/controller_manager/servo_states", cb, 10)
try:
    deadline = time.time() + 10
    while time.time() < deadline and len(states) < 6:
        rclpy.spin_once(node, timeout_sec=0.2)
    expected = {HOME!r}
    expected[3] = {expected_id3}
    actual = {{i: states.get(i) for i in range(1, 7)}}
    print("before", actual, flush=True)
    for sid, value in expected.items():
        if actual.get(sid) is None or abs(actual[sid] - value) > 8:
            raise RuntimeError(f"arm not at expected scan state: {{actual}} expected={{expected}}")
    deadline = time.time() + 10
    while pub.get_subscription_count() < 1 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if pub.get_subscription_count() < 1:
        raise RuntimeError("/servo_controller has no subscriber")
    msg = ServosPosition()
    msg.duration = 5.0
    msg.position_unit = "pulse"
    target = dict(expected)
    target[3] = {target_id3}
    for sid in (6, 5, 4, 3, 2):
        item = ServoPosition()
        item.id = sid
        item.position = float(target[sid])
        msg.position.append(item)
    pub.publish(msg)
    print("sent", target, flush=True)
    time.sleep(6)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.2)
    after = {{i: states.get(i) for i in range(1, 7)}}
    print("after", after, flush=True)
    if after.get(3) is None or abs(after[3] - {target_id3}) > 8:
        raise RuntimeError(f"ID3 feedback mismatch: {{after}}")
finally:
    node.destroy_node()
    rclpy.shutdown()
'''


def move(target_id3: int, expected_id3: int):
    payload = base64.b64encode(arm_script(target_id3, expected_id3).encode()).decode()
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        + repr(
            "export ROS_DOMAIN_ID=100; "
            "source /opt/ros/humble/setup.zsh; "
            "source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"printf %s {payload} | base64 -d > /tmp/d435i_id3_view_scan.py; "
            "python3 /tmp/d435i_id3_view_scan.py"
        )
    )
    env = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
    command = ["sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    result = subprocess.run(command, env=env, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=40)
    print(result.stdout, end="")
    if result.returncode:
        raise RuntimeError(f"remote ID3={target_id3} failed rc={result.returncode}")


def audit(target_id3: int, output: Path, roi):
    command = [sys.executable, str(COMMAND_DIR / "d435i_depth_audit.py"),
               "--frames", "8", "--timeout", "40", "--output-dir", str(output),
               "--support-roi", *(str(v) for v in roi)]
    result = subprocess.run(command, text=True, timeout=75)
    if result.returncode:
        raise RuntimeError(f"local D435i audit failed ID3={target_id3}")
    report = json.loads((output / "report.json").read_text())
    samples = report["samples"]
    summary = {
        "id3": target_id3,
        "frames": len(samples),
        "errors": report["errors"],
        "red_valid_fraction_min": min(x["depth_valid_red_fraction"] for x in samples),
        "red_valid_fraction_median": sorted(x["depth_valid_red_fraction"] for x in samples)[len(samples)//2],
        "red_points_above_support_5mm_max": max(x["red_points_above_support_5mm"] for x in samples),
        "red_points_above_support_5mm_min": min(x["red_points_above_support_5mm"] for x in samples),
        "support_plane_rms_mm_median": sorted(x["support_plane_rms_mm"] for x in samples)[len(samples)//2],
        "header_stamps_all_equal": all(x["header_stamps_equal"] for x in samples),
    }
    (output / "scan_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id3", nargs="+", type=int, default=[90, 130])
    ap.add_argument("--support-roi", nargs=4, type=int, default=[100, 300, 350, 430])
    ap.add_argument("--output-root", type=Path,
                    default=Path("/ws/docs/真机/tmp/data/d435i_id3_scan"))
    args = ap.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    results = []
    previous = 110
    try:
        for value in args.id3:
            print(f"=== ID3={value}: move ===", flush=True)
            move(value, previous)
            output = args.output_root / f"id3_{value}"
            print(f"=== ID3={value}: local D435i audit ===", flush=True)
            results.append(audit(value, output, args.support_roi))
            previous = value
    finally:
        print("=== return home ===", flush=True)
        move(110, previous)
    (args.output_root / "scan_summary.json").write_text(
        json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    main()
