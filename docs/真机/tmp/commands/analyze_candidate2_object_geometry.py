#!/usr/bin/env python3
"""Offline geometry report for current candidate 2 and segmented object.

Transforms metadata bbox corners from camera frame to base using home endpoint
and hand2cam. Does not call ROS or publish servo commands.
"""
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np

sys.path.insert(0, "/ws/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import (  # noqa: E402
    grasp_to_matrix,
    load_grasps,
    load_matrix_yaml,
    quat_to_matrix,
)

CSV = "/ws/gpd_screenshots/grasps.csv"
METADATA = "/ws/gpd_screenshots/object.json"
CAMERA_INFO = "/ws/docs/真机/received/camera_info.yaml"
ENDPOINT = quat_to_matrix(
    0.1311233567, 0.0, 0.1016408255,
    0.8763066800, 0.0, 0.4817536741, 0.0,
)


def fmt(v):
    return [round(float(x) * 1000.0, 3) for x in v]


def main():
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    t = ENDPOINT @ hand2cam
    meta = json.loads(Path(METADATA).read_text())
    lo = np.asarray(meta["bbox_min"], dtype=float)
    hi = np.asarray(meta["bbox_max"], dtype=float)
    corners = []
    for bits in product((0, 1), repeat=3):
        p = np.array([hi[i] if bits[i] else lo[i] for i in range(3)] + [1.0])
        corners.append((t @ p)[:3])
    corners = np.asarray(corners)
    center_cam = np.asarray(meta["center"], dtype=float)
    center_base = (t @ np.r_[center_cam, 1.0])[:3]
    grasps = load_grasps(CSV)
    candidate = next(g for g in grasps if int(g["index"]) == 2)
    candidate_cam = np.array([candidate["px"], candidate["py"], candidate["pz"]])
    candidate_base = (t @ np.r_[candidate_cam, 1.0])[:3]

    print("READ-ONLY candidate 2/object geometry report")
    print("No ROS/IK/servo command used.")
    print("object center base (from observed cloud):", fmt(center_base), "mm")
    print("object bbox base min:", fmt(corners.min(axis=0)), "mm")
    print("object bbox base max:", fmt(corners.max(axis=0)), "mm")
    print("candidate 2 base target:", fmt(candidate_base), "mm")
    print("candidate - observed cloud center:", fmt(candidate_base - center_base), "mm")
    print("observed cloud size:", [round(v * 1000, 3) for v in meta["observed_cloud_size"]], "mm")
    print("manual object height:", meta.get("measured_object_height"), "m")
    print("Decision: candidate target is not yet a validated TCP/contact-center target.")
    print("Next: no human action; use geometry report before any arm movement.")


if __name__ == "__main__":
    main()
