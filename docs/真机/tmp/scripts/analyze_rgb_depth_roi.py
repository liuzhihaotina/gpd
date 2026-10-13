#!/usr/bin/env python3
"""Diagnose red RGB ROI against raw depth cloud.

Offline only. Compares identity projection (registered cloud), reported
Depth->RGB TF, and inverse TF. Writes an RGB overlay and JSON report.
No ROS, IK, or servo command.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

RGB_K = np.array([
    [418.42498779296875, 0.0, 328.4870910644531],
    [0.0, 419.2416687011719, 183.36000061035156],
    [0.0, 0.0, 1.0],
])
# Matrix reported by `tf2_echo depth_camera_link rgb_camera_link`.
TF_REPORTED = np.array([
    [1.000, 0.010, 0.000, -0.010],
    [-0.010, 1.000, 0.005, 0.000],
    [-0.000, -0.005, 1.000, 0.001],
    [0.000, 0.000, 0.000, 1.000],
])


def read_xyz(path):
    with open(path, "rb") as stream:
        count = 0
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD has no DATA line")
            if line.startswith(b"POINTS"):
                count = int(line.split()[1])
            if line.startswith(b"DATA"):
                break
        payload = stream.read()
    stride = len(payload) // count
    data = np.frombuffer(payload[:count * stride], dtype=np.uint8).reshape(count, stride)
    xyz = data[:, :12].copy().view(np.float32).reshape(count, 3).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def ransac_plane(points, threshold=0.006, iterations=500):
    rng = np.random.default_rng(42)
    best = None
    best_count = -1
    for _ in range(iterations):
        p0, p1, p2 = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -normal.dot(p0)
        dist = np.abs(points.dot(normal) + d)
        count = int((dist < threshold).sum())
        if count > best_count:
            best_count = count
            best = (normal, d)
    normal, d = best
    if normal[2] < 0:
        normal, d = -normal, -d
    # Same convention as segment_object.py: positive points above table.
    height = -(points.dot(normal) + d)
    return normal, d, height


def red_mask(image):
    rgb = np.asarray(image, dtype=np.int16)
    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    return (r > 90) & (r > 1.35 * g) & (r > 1.35 * b) & ((r - g) > 25)


def transform(points, matrix):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def project(points, width, height):
    z = points[:, 2]
    valid = z > 0.01
    u = np.full(len(points), -1, dtype=np.int32)
    v = np.full(len(points), -1, dtype=np.int32)
    u[valid] = np.rint(RGB_K[0, 0] * points[valid, 0] / z[valid] + RGB_K[0, 2]).astype(np.int32)
    v[valid] = np.rint(RGB_K[1, 1] * points[valid, 1] / z[valid] + RGB_K[1, 2]).astype(np.int32)
    valid &= (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u, v, valid


def stats_for(name, transformed, heights, mask):
    height, width = mask.shape
    u, v, valid = project(transformed, width, height)
    red = np.zeros(len(transformed), dtype=bool)
    indices = np.flatnonzero(valid)
    red[indices] = mask[v[indices], u[indices]]
    above = heights >= 0.005
    selected = red & above
    selected_points = transformed[selected]
    result = {
        "projection": name,
        "projected_points": int(valid.sum()),
        "red_mask_points": int(red.sum()),
        "red_above_table_points": int(selected.sum()),
    }
    if len(selected_points):
        result.update({
            "red_above_center_m": selected_points.mean(axis=0).tolist(),
            "red_above_bbox_min_m": selected_points.min(axis=0).tolist(),
            "red_above_bbox_max_m": selected_points.max(axis=0).tolist(),
            "red_above_size_m": (selected_points.max(axis=0) - selected_points.min(axis=0)).tolist(),
            "red_above_height_percentiles_m": np.percentile(heights[selected], [0, 25, 50, 75, 100]).tolist(),
        })
    return result, u, v, valid, selected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True, type=Path)
    parser.add_argument("--rgb", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()

    points = read_xyz(args.pcd)
    image = Image.open(args.rgb).convert("RGB")
    mask = red_mask(image)
    normal, d, heights = ransac_plane(points)
    transforms = {
        "identity_registered": np.eye(4),
        "reported_tf": TF_REPORTED,
        "inverse_reported_tf": np.linalg.inv(TF_REPORTED),
    }
    reports = []
    projections = {}
    for name, matrix in transforms.items():
        transformed = transform(points, matrix)
        report, u, v, valid, selected = stats_for(name, transformed, heights, mask)
        reports.append(report)
        projections[name] = (u, v, valid, selected)
        print(json.dumps(report, ensure_ascii=False))

    best = max(reports, key=lambda item: item["red_above_table_points"])
    best_name = best["projection"]
    u, v, valid, selected = projections[best_name]
    overlay = image.copy()
    draw = ImageDraw.Draw(overlay)
    y_mask, x_mask = np.where(mask)
    if len(x_mask):
        draw.rectangle((int(x_mask.min()), int(y_mask.min()), int(x_mask.max()), int(y_mask.max())), outline=(255, 255, 0), width=2)
    # Gray: all projected points, cyan: red ROI, green: red ROI above table.
    for idx in np.flatnonzero(valid)[::20]:
        draw.point((int(u[idx]), int(v[idx])), fill=(130, 130, 130))
    for idx in np.flatnonzero(selected):
        x, y = int(u[idx]), int(v[idx])
        draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=(0, 255, 0))
    draw.text((10, 10), f"best={best_name} green=red ROI & above table", fill=(255, 255, 0))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    overlay.save(args.output)
    full = {
        "pcd": str(args.pcd),
        "rgb": str(args.rgb),
        "raw_points": int(len(points)),
        "red_pixels": int(mask.sum()),
        "plane_normal": normal.tolist(),
        "plane_d": float(d),
        "best_projection": best_name,
        "projections": reports,
        "servo_command_sent": False,
    }
    args.report.write_text(json.dumps(full, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"best projection: {best_name}")
    print(f"saved overlay: {args.output}")
    print(f"saved report: {args.report}")


if __name__ == "__main__":
    main()
