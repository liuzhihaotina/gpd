#!/usr/bin/env python3
"""Collect isolated D435i eye-in-hand samples across safe servo poses.

Moves IDs 6..2 only; ID1 stays open. Saves RGB, FK, feedback, CameraInfo,
AprilTag 36h11 ID100 pose, and sample acceptance diagnostics. Aurora files are
never read or modified.
"""
from __future__ import annotations
import base64, json, os, shlex, subprocess, sys, time
from pathlib import Path
# D435i runs in ROS domain 100; enforce this locally before rclpy.init().
os.environ.setdefault("ROS_DOMAIN_ID", "100")
os.environ.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

D = Path(__file__).resolve().parent
sys.path.insert(0, str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}
# Moderate, separated poses. All must keep board visible and avoid contact.
POSES = [
    ("home", HOME),
    ("front_low", {6: 500, 5: 580, 4: 800, 3: 150, 2: 500, 1: 300}),
    ("back_high", {6: 500, 5: 620, 4: 850, 3: 70, 2: 500, 1: 300}),
    ("left", {6: 470, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}),
    ("right", {6: 530, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}),
    ("front_left", {6: 480, 5: 570, 4: 790, 3: 145, 2: 500, 1: 300}),
    ("back_right", {6: 520, 5: 635, 4: 855, 3: 75, 2: 500, 1: 300}),
    ("pitch_left", {6: 480, 5: 620, 4: 810, 3: 145, 2: 500, 1: 300}),
    ("pitch_right", {6: 520, 5: 580, 4: 840, 3: 75, 2: 500, 1: 300}),
    # Hold out for validation; not used by solver later.
    ("holdout_left_high", {6: 460, 5: 625, 4: 805, 3: 155, 2: 500, 1: 300}),
    ("holdout_right_low", {6: 540, 5: 575, 4: 845, 3: 65, 2: 500, 1: 300}),
]

REMOTE_INNER = r'''import json, sys, time
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
expected = __EXPECTED__
target = __TARGET__
rclpy.init(); n = rclpy.create_node("d435i_handeye_move")
pub = n.create_publisher(ServosPosition, "/servo_controller", 1)
states = {}
def cb(msg):
    for s in msg.servo_state: states[int(s.id)] = int(s.position)
n.create_subscription(ServoStateList, "/controller_manager/servo_states", cb, 10)
fk = n.create_client(GetRobotPose, "/kinematics/get_current_pose")
def spin_for(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=.1)
def pose_dict():
    if not fk.wait_for_service(timeout_sec=5): raise RuntimeError("FK service unavailable")
    f = fk.call_async(GetRobotPose.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError("FK timeout")
    p = f.result().pose
    return {"position_xyz_m":[p.position.x,p.position.y,p.position.z],"orientation_wxyz":[p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z]}
try:
    spin_for(2.0)
    before = {i: states.get(i) for i in range(1,7)}
    for sid, val in expected.items():
        if before.get(sid) is None or abs(before[sid] - val) > 8:
            raise RuntimeError(f"unexpected before state={before} expected={expected}")
    while pub.get_subscription_count() < 1:
        rclpy.spin_once(n, timeout_sec=.2)
    msg = ServosPosition(); msg.duration = 6.0; msg.position_unit = "pulse"
    for sid in (6,5,4,3,2):
        x = ServoPosition(); x.id = sid; x.position = float(target[sid]); msg.position.append(x)
    pub.publish(msg); spin_for(7.5)
    after = {i: states.get(i) for i in range(1,7)}
    for sid, val in target.items():
        if after.get(sid) is None or abs(after[sid] - val) > 8:
            raise RuntimeError(f"feedback mismatch state={after} target={target}")
    print(json.dumps({"before":before,"after":after,"fk":pose_dict()}), flush=True)
finally:
    n.destroy_node(); rclpy.shutdown()
'''


def move_pose(target: dict[int, int], expected: dict[int, int]) -> dict:
    inner = REMOTE_INNER.replace("__EXPECTED__", repr(expected)).replace("__TARGET__", repr(target))
    payload = base64.b64encode(inner.encode()).decode()
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        + shlex.quote(
            "export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
            "source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"printf %s {payload} | base64 -d > /tmp/d435i_handeye_move.py; "
            "python3 /tmp/d435i_handeye_move.py"
        )
    )
    env = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
    p = subprocess.run([
        "sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote
    ], env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    print(p.stdout, end="", flush=True)
    if p.returncode:
        raise RuntimeError(f"remote move failed rc={p.returncode}")
    lines = [x for x in p.stdout.splitlines() if x.startswith("{") and x.endswith("}")]
    if not lines: raise RuntimeError("remote move returned no JSON")
    return json.loads(lines[-1])


def rgb_array(msg: Image) -> np.ndarray:
    a = np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                   strides=(msg.step, 3, 1)).copy()
    return a[:, :, ::-1] if msg.encoding == "bgr8" else a


def capture_sample(out: Path, sample_id: str, fk_data: dict) -> dict:
    pose_dir = out / sample_id; pose_dir.mkdir()
    rclpy.init(); node = rclpy.create_node(f"d435i_handeye_capture_{sample_id}")
    latest = {}; info = {}
    def rgb_cb(msg): latest[msg.header.stamp.sec, msg.header.stamp.nanosec] = msg
    def ci_cb(msg): info["msg"] = msg
    node.create_subscription(Image, "/camera/camera/color/image_raw", rgb_cb, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/camera/camera/color/camera_info", ci_cb, qos_profile_sensor_data)
    rows = []; deadline = time.monotonic() + 20; last = None
    try:
        # Allow DDS discovery before judging the first frame. This is needed
        # when a short-lived per-pose node joins the existing root driver.
        discovery_deadline = time.monotonic() + 3.0
        while time.monotonic() < discovery_deadline and (not latest or "msg" not in info):
            rclpy.spin_once(node, timeout_sec=.1)
        while time.monotonic() < deadline and len(rows) < 6:
            rclpy.spin_once(node, timeout_sec=.08)
            if not latest: continue
            stamp = max(latest)
            if stamp == last: continue
            last = stamp; image = rgb_array(latest[stamp])
            image_path = pose_dir / f"rgb_{len(rows)+1:02d}.png"
            from PIL import Image as PILImage
            PILImage.fromarray(image).save(image_path)
            if "msg" not in info: continue
            ci = info["msg"]
            K = [float(x) for x in ci.k]
            cmd = [str(D / "d435i_marker_pose"), str(image_path), "0.02475",
                   str(K[0]), str(K[4]), str(K[2]), str(K[5])]
            det = subprocess.run(cmd, text=True, capture_output=True, timeout=5)
            row = {"stamp": list(stamp), "image": str(image_path), "detector_rc": det.returncode}
            if det.returncode == 0:
                row["marker"] = json.loads(det.stdout)
            else:
                row["detector_stderr"] = det.stderr.strip()
            rows.append(row)
            time.sleep(.05)
    finally:
        node.destroy_node(); rclpy.shutdown()
    detected = [r for r in rows if "marker" in r]
    result = {
        "sample_id": sample_id,
        "frames": len(rows),
        "detected_frames": len(detected),
        "fk": fk_data["fk"],
        "feedback": fk_data["after"],
        "camera_info": ({"width": info["msg"].width, "height": info["msg"].height,
                         "frame_id": info["msg"].header.frame_id, "K": list(info["msg"].k),
                         "D": list(info["msg"].d)} if "msg" in info else None),
        "rows": rows,
        "accepted": len(detected) >= 3 and max(float(r["marker"]["rms_px"]) for r in detected) < 2.0,
        "marker_size_m": 0.02475,
        "marker_dictionary": "APRILTAG_36h11",
        "marker_id": 100,
    }
    (pose_dir / "sample.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"sample={sample_id} frames={len(rows)} detected={len(detected)} accepted={result['accepted']}", flush=True)
    return result


def main():
    ts = time.strftime("%Y%m%d_%H%M%S")
    out = Path("/ws/docs/真机/tmp/data") / f"d435i_handeye_{ts}"
    out.mkdir(parents=True, exist_ok=False)
    (out / "pose_plan.json").write_text(json.dumps({"poses": POSES, "holdout": ["holdout_left_high", "holdout_right_low"], "marker_size_m": 0.02475}, indent=2), encoding="utf-8")
    results = []; previous = HOME
    try:
        for name, target in POSES:
            print(f"=== move {name} target={target} ===", flush=True)
            move_data = move_pose(target, previous)
            result = capture_sample(out, name, move_data)
            results.append(result)
            previous = target
    finally:
        print("=== return home ===", flush=True)
        try:
            subprocess.run([sys.executable, str(D / "return_home_safe.py")], check=False, timeout=100)
        except Exception as exc:
            print(f"home recovery error: {exc}", flush=True)
    summary = {
        "schema": "d435i-handeye-collection-v1",
        "output": str(out), "marker_size_m": 0.02475,
        "results": [{"sample_id": r["sample_id"], "accepted": r["accepted"], "detected_frames": r["detected_frames"]} for r in results],
        "accepted_training_candidates": [r["sample_id"] for r in results if r["accepted"] and not r["sample_id"].startswith("holdout")],
        "holdout_candidates": [r["sample_id"] for r in results if r["accepted"] and r["sample_id"].startswith("holdout")],
        "servo_command_sent": True,
    }
    (out / "collection_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)

if __name__ == "__main__":
    main()
