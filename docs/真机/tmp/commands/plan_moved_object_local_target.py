#!/usr/bin/env python3
"""Plan moved-object target using paired old-position empirical correction.

Offline only. Correction is valid only as an experiment for same camera/table,
same red block, unchanged orientation. It is not written to hand-eye YAML.
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "/ws/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import load_matrix_yaml, quat_to_matrix  # noqa: E402

OLD_REPORT = Path("/tmp/old_red_center.json")
NEW_REPORT = Path("/ws/docs/真机/tmp/data/aurora930_1791375733_092000000_red_center.json")
CAMERA_INFO = "/ws/docs/真机/received/camera_info.yaml"
KNOWN_OLD_CENTER = np.array([0.263343, 0.045677, 0.026297])
OUTPUT = Path("/ws/docs/真机/tmp/data/moved_object_local_plan.json")


def camera_to_base(point):
    endpoint = quat_to_matrix(
        0.1311233567, 0.0, 0.1016408255,
        0.8763066800, 0.0, 0.4817536741, 0.0,
    )
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    return (endpoint @ hand2cam @ np.r_[point, 1.0])[:3]


def main():
    old = json.loads(OLD_REPORT.read_text())
    new = json.loads(NEW_REPORT.read_text())
    old_camera = np.array(old["estimated_physical_center_m"])
    new_camera = np.array(new["estimated_physical_center_m"])
    old_base_raw = camera_to_base(old_camera)
    new_base_raw = camera_to_base(new_camera)
    paired_delta = KNOWN_OLD_CENTER - old_base_raw
    new_center = new_base_raw + paired_delta
    plan = {
        "method": "old-position paired translation correction",
        "scope": "same camera/table/block; unchanged block orientation; experimental",
        "old_base_raw_m": old_base_raw.tolist(),
        "known_old_center_m": KNOWN_OLD_CENTER.tolist(),
        "paired_delta_m": paired_delta.tolist(),
        "new_base_raw_m": new_base_raw.tolist(),
        "new_center_target_m": new_center.tolist(),
        "pregrasp_80mm_m": (new_center + np.array([0, 0, 0.080])).tolist(),
        "pregrasp_50mm_m": (new_center + np.array([0, 0, 0.050])).tolist(),
        "pitch_deg": 40.0,
        "id2_experimental": 513,
        "servo_command_sent": False,
        "warning": "high pregrasp must be visually confirmed; do not execute center directly",
    }
    OUTPUT.write_text(json.dumps(plan, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(plan, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
