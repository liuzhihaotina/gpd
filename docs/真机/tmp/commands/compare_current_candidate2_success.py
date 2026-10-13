#!/usr/bin/env python3
"""Offline comparison: current GPD candidate 2 vs successful red-block grasp.

No ROS, no IK call, no servo command. Values with different reference origins
are reported separately; script does not invent a TCP correction.
"""
import json
import sys
from pathlib import Path

import numpy as np

BRIDGE = Path("/ws/aurora930_ros2_pcd_bridge")
sys.path.insert(0, str(BRIDGE))
from gpd_pose_to_arm import (  # noqa: E402
    decompose_to_arm,
    grasp_to_matrix,
    load_grasps,
    load_matrix_yaml,
    quat_to_matrix,
)

CSV = "/ws/gpd_screenshots/grasps.csv"
CAMERA_INFO = "/ws/docs/真机/received/camera_info.yaml"
ENDPOINT = quat_to_matrix(
    0.1311233567, 0.0, 0.1016408255,
    0.8763066800, 0.0, 0.4817536741, 0.0,
)
SUCCESS_FINAL = np.array([0.262667, 0.042166, 0.012916])
SUCCESS_TOP = np.array([0.263476, 0.045700, 0.040513])
SUCCESS_CENTER = np.array([0.263343, 0.045677, 0.026297])
MEASURED_HEIGHT = 0.028


def mm(v):
    return (np.asarray(v) * 1000.0).round(3).tolist()


def main():
    grasps = load_grasps(CSV)
    row = next((g for g in grasps if int(g["index"]) == 2), None)
    if row is None:
        raise SystemExit("grasps.csv has no candidate index=2")
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    converted = decompose_to_arm(ENDPOINT @ hand2cam @ grasp_to_matrix(row))
    candidate = np.asarray(converted["position"], dtype=float)
    print("READ-ONLY candidate comparison")
    print("No ROS/IK/servo command used.")
    print("candidate=2 converted base position:", mm(candidate), "mm")
    print("candidate pitch/yaw/roll_lost:",
          round(converted["pitch_deg"], 3),
          round(converted["yaw_deg"], 3),
          round(converted["roll_lost_deg"], 3), "deg")
    print("candidate grasp width:", round(float(row["grasp_width"]) * 1000, 3), "mm")
    print()
    print("successful final FK:", mm(SUCCESS_FINAL), "mm")
    print("successful top-reference FK:", mm(SUCCESS_TOP), "mm")
    print("successful center-reference FK:", mm(SUCCESS_CENTER), "mm")
    print("candidate minus successful final (reference-mixed; diagnostic only):",
          mm(candidate - SUCCESS_FINAL), "mm")
    print("candidate minus successful center (reference-mixed; diagnostic only):",
          mm(candidate - SUCCESS_CENTER), "mm")
    print()
    print("measured object height:", MEASURED_HEIGHT * 1000, "mm")
    print("center drop from top:", MEASURED_HEIGHT * 500, "mm")
    print("Decision: no automatic target correction; candidate is offline-only.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
