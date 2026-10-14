#!/usr/bin/env python3
"""Read-only multi-frame red-block pose sampler for Aurora aligned RGB/cloud.

Subscribes RGB, RGB camera info, and registered PointCloud2. Produces a robust
multi-frame pose in cloud geometry coordinates. No robot command or parameter
change.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoStateList

HOME_ID6_TO_ID2 = [500, 600, 825, 110, 500]
OPEN_GRIPPER_ID1 = 300


def largest_component(mask: np.ndarray) -> np.ndarray:
    height, width = mask.shape
    seen = np.zeros_like(mask, bool)
    best: list[tuple[int, int]] = []
    for sy, sx in zip(*np.where(mask)):
        if seen[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        seen[sy, sx] = True
        component: list[tuple[int, int]] = []
        while stack:
            y, x = stack.pop()
            component.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if (0 <= ny < height and 0 <= nx < width and mask[ny, nx]
                        and not seen[ny, nx]):
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) > len(best):
            best = component
    output = np.zeros_like(mask, bool)
    if best:
        yy, xx = zip(*best)
        output[np.asarray(yy), np.asarray(xx)] = True
    return output


def red_mask_and_axis(message: Image):
    if message.encoding not in ("rgb8", "bgr8"):
        raise RuntimeError(f"unexpected RGB encoding: {message.encoding}")
    image = np.ndarray(
        (message.height, message.width, 3), dtype=np.uint8,
        buffer=message.data, strides=(message.step, 3, 1),
    ).astype(np.float32)
    if message.encoding == "bgr8":
        image = image[:, :, ::-1]
    red, green, blue = image[:, :, 0], image[:, :, 1], image[:, :, 2]
    mask = largest_component(
        (red > 90) & (red > 1.35 * green) &
        (red > 1.35 * blue) & ((red - green) > 25)
    )
    yy, xx = np.where(mask)
    if len(xx) < 5:
        raise ValueError("red component missing")
    coordinates = np.column_stack((xx.astype(float), yy.astype(float)))
    center = coordinates.mean(axis=0)
    centered = coordinates - center
    covariance = centered.T @ centered / len(centered)
    values, vectors = np.linalg.eigh(covariance)
    order = np.argsort(values)[::-1]
    major = vectors[:, order[0]]
    if major[0] < 0 or (abs(major[0]) < 1e-9 and major[1] < 0):
        major = -major
    ratio = float(values[order[0]] / max(values[order[1]], 1e-9))
    projections = centered @ major
    extent = float(np.percentile(projections, 95) - np.percentile(projections, 5))
    bbox = [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())]
    return mask, center, major, ratio, extent, bbox


def cloud_xyz(message: PointCloud2) -> np.ndarray:
    points = point_cloud2.read_points_numpy(
        message, field_names=("x", "y", "z"), skip_nans=True
    )
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1)]


def fit_plane(points: np.ndarray, threshold: float, seed: int):
    if len(points) < 1000:
        raise ValueError("too few cloud points")
    rng = np.random.default_rng(seed)
    sample_count = min(len(points), 20000)
    sample = points[rng.choice(len(points), sample_count, replace=False)]
    best = None
    best_count = -1
    for _ in range(240):
        p0, p1, p2 = sample[rng.choice(sample_count, 3, replace=False)]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -normal.dot(p0)
        count = int((np.abs(sample @ normal + d) < threshold).sum())
        if count > best_count:
            best, best_count = (normal, d), count
    if best is None:
        raise ValueError("RANSAC failed")
    normal, d = best
    inlier_sample = sample[np.abs(sample @ normal + d) < threshold]
    center = inlier_sample.mean(axis=0)
    _, _, vh = np.linalg.svd(inlier_sample - center, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = -normal.dot(center)
    if normal[2] < 0:
        normal, d = -normal, -d
    signed = points @ normal + d
    inliers = np.abs(signed) < threshold
    residuals = signed[inliers]
    heights = -signed
    return normal, float(d), heights, inliers, residuals


def undistorted_ray(pixel: np.ndarray, camera_info: CameraInfo) -> np.ndarray:
    fx, fy, cx, cy = camera_info.k[0], camera_info.k[4], camera_info.k[2], camera_info.k[5]
    xd, yd = (pixel[0] - cx) / fx, (pixel[1] - cy) / fy
    x, y = float(xd), float(yd)
    distortion = list(camera_info.d) + [0.0] * (5 - len(camera_info.d))
    k1, k2, p1, p2, k3 = distortion[:5]
    for _ in range(10):
        r2 = x*x + y*y
        radial = 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
        dx = 2*p1*x*y + p2*(r2 + 2*x*x)
        dy = p1*(r2 + 2*y*y) + 2*p2*x*y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return np.array([x, y, 1.0])


def intersect(ray: np.ndarray, normal: np.ndarray, d: float, height: float):
    denominator = float(normal @ ray)
    if abs(denominator) < 1e-9:
        raise ValueError("ray parallel to plane")
    scale = (-height - d) / denominator
    if scale <= 0:
        raise ValueError("intersection behind camera")
    return ray * scale


def project_registered(points: np.ndarray, camera_info: CameraInfo,
                       width: int, height: int):
    z = points[:, 2]
    valid = z > 0.01
    u = np.full(len(points), -1, dtype=np.int32)
    v = np.full(len(points), -1, dtype=np.int32)
    u[valid] = np.rint(
        camera_info.k[0] * points[valid, 0] / z[valid] + camera_info.k[2]
    ).astype(np.int32)
    v[valid] = np.rint(
        camera_info.k[4] * points[valid, 1] / z[valid] + camera_info.k[5]
    ).astype(np.int32)
    valid &= (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u, v, valid


def process_frame(rgb: Image, cloud: PointCloud2, camera_info: CameraInfo,
                  object_height: float, plane_threshold: float,
                  top_tolerance: float, index: int,
                  allow_known_height_fallback: bool = False):
    mask, center_px, major_px, direction_ratio, extent, bbox = red_mask_and_axis(rgb)
    points = cloud_xyz(cloud)
    normal, d, heights, table_inliers, residuals = fit_plane(
        points, plane_threshold, 42 + index
    )
    u, v, projected = project_registered(points, camera_info, rgb.width, rgb.height)
    red_points = np.zeros(len(points), bool)
    indices = np.flatnonzero(projected)
    red_points[indices] = mask[v[indices], u[indices]]
    top = (
        red_points &
        (heights >= object_height - top_tolerance) &
        (heights <= object_height + top_tolerance)
    )
    top_count = int(top.sum())
    red_pixels = int(mask.sum())
    red_cloud_points = int(red_points.sum())
    top_heights = heights[top]
    top_height = float(np.median(top_heights)) if top_count else float("nan")
    top_point_median = np.median(points[top], axis=0) if top_count else np.full(3, np.nan)
    top_point_center = top_point_median + normal * (object_height / 2.0)

    top_center = intersect(undistorted_ray(center_px, camera_info), normal, d, object_height)
    center = top_center + normal * (object_height / 2.0)
    half_axis = max(extent * 0.25, 5.0)
    a = intersect(undistorted_ray(center_px - major_px * half_axis, camera_info),
                  normal, d, object_height)
    b = intersect(undistorted_ray(center_px + major_px * half_axis, camera_info),
                  normal, d, object_height)
    axis = b - a
    axis -= normal * float(axis @ normal)
    axis /= max(np.linalg.norm(axis), 1e-12)
    yaw = math.degrees(math.atan2(axis[1], axis[0])) % 180.0
    return {
        "index": index,
        "rgb_stamp": [rgb.header.stamp.sec, rgb.header.stamp.nanosec],
        "cloud_stamp": [cloud.header.stamp.sec, cloud.header.stamp.nanosec],
        "cloud_frame": cloud.header.frame_id,
        "red_pixels": red_pixels,
        "rgb_center_px": center_px.tolist(),
        "rgb_bbox_xyxy_px": bbox,
        "red_cloud_points": red_cloud_points,
        "depth_fraction": red_cloud_points / max(red_pixels, 1),
        "top_points": top_count,
        "top_height_m": top_height,
        "height_validation": (
            "registered_top_points"
            if top_count else
            "known_object_height_only" if allow_known_height_fallback else
            "missing_top_points"
        ),
        "center_m": center.tolist(),
        "top_point_median_m": top_point_median.tolist(),
        "top_point_center_m": top_point_center.tolist(),
        "axis": axis.tolist(),
        "yaw_mod_180_deg": yaw,
        "direction_ratio": direction_ratio,
        "table_normal": normal.tolist(),
        "table_rms_m": float(np.sqrt(np.mean(residuals * residuals))),
        "table_inlier_fraction": float(table_inliers.mean()),
    }


def circular_axis_median(values: np.ndarray) -> float:
    angles = np.radians(values * 2.0)
    mean = math.atan2(np.sin(angles).mean(), np.cos(angles).mean())
    return (math.degrees(mean) / 2.0) % 180.0


def axis_difference(values: np.ndarray, reference: float) -> np.ndarray:
    return np.abs((values - reference + 90.0) % 180.0 - 90.0)


def stamp_seconds(message) -> float:
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--frames", type=int, default=10)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--max-receipt-gap", type=float, default=0.08)
    ap.add_argument("--max-stamp-gap", type=float, default=0.03)
    ap.add_argument("--object-height", type=float, default=0.028)
    ap.add_argument("--plane-threshold", type=float, default=0.003)
    ap.add_argument("--top-tolerance", type=float, default=0.004)
    ap.add_argument("--min-valid-frames", type=int, default=5)
    ap.add_argument("--min-top-points", type=int, default=30)
    ap.add_argument("--min-depth-fraction", type=float, default=0.02)
    ap.add_argument("--max-center-mad", type=float, default=0.003)
    ap.add_argument("--max-height-mad", type=float, default=0.003)
    ap.add_argument("--max-yaw-mad-deg", type=float, default=3.0)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--allow-low-confidence", action="store_true")
    ap.add_argument("--allow-known-height-fallback", action="store_true",
                    help="allow RGB/table-plane center when top depth is absent; "
                         "requires known object height and marks weaker validation")
    ap.add_argument("--require-home-arm-state", action="store_true",
                    help="require ID6..2 home and ID1 open throughout sampling")
    ap.add_argument("--home-pulse-tolerance", type=int, default=8)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("online_red_object_pose_sampler")
    latest = {}
    arrivals = {}
    samples = []
    errors = []
    last_pair = None
    servo_latest = {}
    servo_min = {}
    servo_max = {}
    rejection_reasons = []
    endpoint_pose = None

    def servo_callback(message):
        for item in message.servo_state:
            servo_id = int(item.id)
            pulse = int(item.position)
            servo_latest[servo_id] = pulse
            servo_min[servo_id] = min(servo_min.get(servo_id, pulse), pulse)
            servo_max[servo_id] = max(servo_max.get(servo_id, pulse), pulse)

    def callback(key):
        def receive(message):
            latest[key] = message
            arrivals[key] = time.monotonic()
        return receive

    node.create_subscription(
        Image, "/depth_cam/rgb/image_raw", callback("rgb"), qos_profile_sensor_data
    )
    node.create_subscription(
        PointCloud2, "/depth_cam/depth_registered/points", callback("cloud"),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        CameraInfo, "/depth_cam/rgb/camera_info", callback("info"),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        ServoStateList, "/controller_manager/servo_states", servo_callback, 10
    )
    fk_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and len(samples) < args.frames:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not all(key in latest for key in ("rgb", "cloud", "info")):
                continue
            if args.require_home_arm_state:
                expected = dict(zip((6, 5, 4, 3, 2), HOME_ID6_TO_ID2))
                expected[1] = OPEN_GRIPPER_ID1
                if not all(servo_latest.get(key) is not None for key in expected):
                    continue
                if any(abs(servo_latest[key] - value) > args.home_pulse_tolerance
                       for key, value in expected.items()):
                    rejection_reasons.append("arm left required home state during sampling")
                    break
            receipt_gap = abs(arrivals["rgb"] - arrivals["cloud"])
            stamp_gap = abs(stamp_seconds(latest["rgb"]) - stamp_seconds(latest["cloud"]))
            if receipt_gap > args.max_receipt_gap or stamp_gap > args.max_stamp_gap:
                continue
            rgb, cloud, info = latest["rgb"], latest["cloud"], latest["info"]
            pair = (
                rgb.header.stamp.sec, rgb.header.stamp.nanosec,
                cloud.header.stamp.sec, cloud.header.stamp.nanosec,
            )
            if pair == last_pair:
                continue
            last_pair = pair
            try:
                row = process_frame(
                    rgb, cloud, info, args.object_height,
                    args.plane_threshold, args.top_tolerance, len(samples) + 1,
                    args.allow_known_height_fallback,
                )
                row["receipt_gap_s"] = receipt_gap
                row["stamp_gap_s"] = stamp_gap
                normal_frame_ok = (
                    row["red_pixels"] >= 2000
                    and row["top_points"] >= args.min_top_points
                    and row["depth_fraction"] >= args.min_depth_fraction
                    and row["table_rms_m"] <= 0.004
                )
                fallback_frame_ok = (
                    args.allow_known_height_fallback
                    and row["red_pixels"] >= 2000
                    and row["table_rms_m"] <= 0.004
                )
                row["frame_acceptance_mode"] = (
                    "registered_top_depth" if normal_frame_ok else
                    "known_height_fallback" if fallback_frame_ok else
                    "rejected"
                )
                row["frame_accepted"] = normal_frame_ok or fallback_frame_ok
                row["arm_pulses_id6_to_id1"] = [
                    servo_latest.get(key) for key in (6, 5, 4, 3, 2, 1)
                ]
                samples.append(row)
                print("FRAME " + json.dumps(row, ensure_ascii=False), flush=True)
            except Exception as exc:
                error = {"pair": pair, "error": f"{type(exc).__name__}: {exc}"}
                errors.append(error)
                print("FRAME_ERROR " + json.dumps(error), flush=True)

        if args.require_home_arm_state:
            expected = dict(zip((6, 5, 4, 3, 2), HOME_ID6_TO_ID2))
            expected[1] = OPEN_GRIPPER_ID1
            missing = [key for key in expected if key not in servo_latest]
            if missing:
                rejection_reasons.append(f"missing servo feedback IDs: {missing}")
            else:
                unstable = [
                    key for key, value in expected.items()
                    if abs(servo_min[key] - value) > args.home_pulse_tolerance
                    or abs(servo_max[key] - value) > args.home_pulse_tolerance
                ]
                if unstable:
                    rejection_reasons.append(
                        f"arm not stable at required home IDs: {unstable}"
                    )
            if not fk_client.wait_for_service(timeout_sec=5.0):
                rejection_reasons.append("current FK service unavailable")
            else:
                future = fk_client.call_async(GetRobotPose.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
                if not future.done() or future.result() is None:
                    rejection_reasons.append("current FK request failed")
                else:
                    current = future.result().pose
                    endpoint_pose = [
                        float(current.position.x),
                        float(current.position.y),
                        float(current.position.z),
                        float(current.orientation.w),
                        float(current.orientation.x),
                        float(current.orientation.y),
                        float(current.orientation.z),
                    ]
    finally:
        node.destroy_node()
        rclpy.shutdown()

    accepted = [row for row in samples if row["frame_accepted"]]
    if len(accepted) < args.min_valid_frames:
        rejection_reasons.append(
            f"valid_frames {len(accepted)} < {args.min_valid_frames}"
        )
    result = {
        "schema": "red-object-pose-multiframe-v1",
        "frames_requested": args.frames,
        "frames_collected": len(samples),
        "valid_frames": len(accepted),
        "samples": samples,
        "errors": errors,
        "arm_state": {
            "required_home": args.require_home_arm_state,
            "expected_id6_to_id1": HOME_ID6_TO_ID2 + [OPEN_GRIPPER_ID1],
            "pulse_tolerance": args.home_pulse_tolerance,
            "observed_latest_id6_to_id1": [
                servo_latest.get(key) for key in (6, 5, 4, 3, 2, 1)
            ],
            "observed_min_id6_to_id1": [
                servo_min.get(key) for key in (6, 5, 4, 3, 2, 1)
            ],
            "observed_max_id6_to_id1": [
                servo_max.get(key) for key in (6, 5, 4, 3, 2, 1)
            ],
            "stable_at_required_home": (
                args.require_home_arm_state
                and endpoint_pose is not None
                and not any("arm " in reason or "servo " in reason or "FK " in reason
                            for reason in rejection_reasons)
            ),
            "endpoint_pose_xyz_quaternion_wxyz": endpoint_pose,
            "endpoint_source": "kinematics/get_current_pose after sampling",
        },
        "known_height_fallback_enabled": args.allow_known_height_fallback,
        "servo_command_sent": False,
    }
    if accepted:
        centers = np.asarray([row["center_m"] for row in accepted])
        heights = np.asarray([row["top_height_m"] for row in accepted])
        finite_heights = heights[np.isfinite(heights)]
        yaws = np.asarray([row["yaw_mod_180_deg"] for row in accepted])
        center_median = np.median(centers, axis=0)
        center_mad = np.median(np.abs(centers - center_median), axis=0)
        height_median = (float(np.median(finite_heights))
                         if len(finite_heights) else None)
        height_mad = (float(np.median(np.abs(finite_heights - height_median)))
                      if len(finite_heights) else None)
        yaw_median = circular_axis_median(yaws)
        yaw_mad = float(np.median(axis_difference(yaws, yaw_median)))
        frame_ids = sorted(set(row["cloud_frame"] for row in accepted))
        if len(frame_ids) != 1:
            rejection_reasons.append(f"multiple cloud frames: {frame_ids}")
        if float(np.max(center_mad)) > args.max_center_mad:
            rejection_reasons.append(
                f"center_mad {center_mad.tolist()} exceeds {args.max_center_mad}m"
            )
        if height_mad is not None and height_mad > args.max_height_mad:
            rejection_reasons.append(
                f"height_mad {height_mad:.4f}m > {args.max_height_mad:.4f}m"
            )
        if yaw_mad > args.max_yaw_mad_deg:
            rejection_reasons.append(
                f"yaw_mad {yaw_mad:.2f}deg > {args.max_yaw_mad_deg:.2f}deg"
            )
        result.update({
            "height_validation": {
                "mode": (
                    "registered_top_depth" if all(
                        row.get("height_validation") == "registered_top_points"
                        for row in accepted
                    ) else "known_object_height_only"
                ),
                "object_height_m": args.object_height,
                "top_points_min": int(min(row["top_points"] for row in accepted)),
                "depth_fraction_min": float(min(row["depth_fraction"] for row in accepted)),
            },
            "frames": {
                "rgb_pixels": info.header.frame_id or "rgb_camera_link",
                "geometry": frame_ids[0] if len(frame_ids) == 1 else frame_ids,
                "output_center": frame_ids[0] if len(frame_ids) == 1 else "ambiguous",
                "registration_semantics": (
                    "align_mode=true; registered cloud projected directly to RGB grid; "
                    "no extra depth-to-RGB TF"
                ),
            },
            "pose": {
                "center_m": center_median.tolist(),
                "axis_camera_deg_xy_mod_180": yaw_median,
                "axis_is_180deg_symmetric": True,
            },
            "temporal_quality": {
                "center_mad_m": center_mad.tolist(),
                "top_height_median_m": height_median,
                "top_height_mad_m": height_mad,
                "yaw_median_mod_180_deg": yaw_median,
                "yaw_mad_deg": yaw_mad,
            },
        })
    result["quality"] = {
        "accepted": not rejection_reasons,
        "rejection_reasons": rejection_reasons,
    }
    text = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    print("SUMMARY " + text, end="", flush=True)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    if result["quality"]["accepted"] or args.allow_low_confidence:
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
