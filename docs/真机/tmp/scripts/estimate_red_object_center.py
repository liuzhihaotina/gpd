#!/usr/bin/env python3
"""Estimate red-block center and axis from RGB plus sparse registered cloud.

Offline/read-only. Assumptions:
- Aurora align_mode=true.
- Cloud projection is already registered to the RGB pixel grid; no additional
  depth->RGB device transform is applied.
- RGB pixels always use RGB intrinsics and distortion.
- XYZ geometry remains in the cloud message frame (normally depth_camera_link).

RGB supplies full silhouette center/direction. Sparse cloud supplies table/top
height. Measured physical height supplies block center. No robot command.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

RGB_K = np.array([
    [418.42498779296875, 0.0, 328.4870910644531],
    [0.0, 419.2416687011719, 183.36000061035156],
    [0.0, 0.0, 1.0],
], dtype=float)
RGB_D = np.array([
    0.005806580185890198,
    -0.04376459866762161,
    0.00017141499847639352,
    0.000004280539997125743,
    0.025967100635170937,
], dtype=float)


def read_xyz(path: Path) -> np.ndarray:
    with path.open("rb") as stream:
        count = 0
        fields = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD has no DATA line")
            if line.startswith(b"FIELDS"):
                fields = line.decode().split()[1:]
            elif line.startswith(b"POINTS"):
                count = int(line.split()[1])
            elif line.startswith(b"DATA"):
                if line.split()[1] != b"binary":
                    raise ValueError("only binary PCD is supported")
                break
        if fields[:3] != ["x", "y", "z"] or count <= 0:
            raise ValueError(f"unsupported PCD fields/count: {fields}, {count}")
        payload = stream.read()
    stride = len(payload) // count
    if stride < 12:
        raise ValueError(f"invalid PCD stride: {stride}")
    raw = np.frombuffer(payload[:count * stride], dtype=np.uint8).reshape(count, stride)
    xyz = raw[:, :12].copy().view(np.float32).reshape(count, 3).astype(float)
    return xyz[np.isfinite(xyz).all(axis=1)]


def largest_component(mask: np.ndarray) -> np.ndarray:
    height, width = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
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
    output = np.zeros_like(mask, dtype=bool)
    if best:
        yy, xx = zip(*best)
        output[np.asarray(yy), np.asarray(xx)] = True
    return output


def largest_red_component(image: Image.Image) -> np.ndarray:
    rgb = np.asarray(image, dtype=np.int16)
    red, green, blue = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    raw = (
        (red > 90)
        & (red > 1.35 * green)
        & (red > 1.35 * blue)
        & ((red - green) > 25)
    )
    return largest_component(raw)


def fit_table_plane(points: np.ndarray, threshold: float, iterations: int = 800):
    if len(points) < 100:
        raise ValueError("too few cloud points")
    rng = np.random.default_rng(42)
    best_normal = None
    best_d = None
    best_inliers = None
    best_count = -1
    for _ in range(iterations):
        p0, p1, p2 = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -normal.dot(p0)
        inliers = np.abs(points @ normal + d) < threshold
        count = int(inliers.sum())
        if count > best_count:
            best_normal, best_d, best_inliers = normal, d, inliers
            best_count = count
    if best_normal is None:
        raise ValueError("table RANSAC failed")

    # Refine plane by SVD over RANSAC inliers.
    table = points[best_inliers]
    center = table.mean(axis=0)
    _, _, vh = np.linalg.svd(table - center, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = -normal.dot(center)
    if normal[2] < 0:
        normal, d = -normal, -d
    signed = points @ normal + d
    inliers = np.abs(signed) < threshold
    residuals = signed[inliers]
    # Existing project convention: positive height is toward camera/above table.
    heights = -signed
    return normal, float(d), heights, inliers, residuals


def undistorted_ray(pixel: np.ndarray) -> np.ndarray:
    fx, fy = RGB_K[0, 0], RGB_K[1, 1]
    cx, cy = RGB_K[0, 2], RGB_K[1, 2]
    xd = (float(pixel[0]) - cx) / fx
    yd = (float(pixel[1]) - cy) / fy
    x, y = xd, yd
    k1, k2, p1, p2, k3 = RGB_D
    for _ in range(10):
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    ray = np.array([x, y, 1.0], dtype=float)
    return ray


def intersect_height_plane(ray: np.ndarray, normal: np.ndarray, d: float,
                           height: float) -> np.ndarray:
    denominator = float(normal @ ray)
    if abs(denominator) < 1e-9:
        raise ValueError("ray parallel to table/top plane")
    # Above-table height h follows: -(n.p+d)=h -> n.p+d=-h.
    scale = (-height - d) / denominator
    if scale <= 0:
        raise ValueError("plane intersection behind camera")
    return ray * scale


def silhouette_geometry(mask: np.ndarray):
    yy, xx = np.where(mask)
    if len(xx) < 5:
        raise ValueError("red component is empty")
    coordinates = np.column_stack((xx.astype(float), yy.astype(float)))
    center = coordinates.mean(axis=0)
    centered = coordinates - center
    covariance = centered.T @ centered / len(centered)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    order = np.argsort(eigenvalues)[::-1]
    eigenvalues = eigenvalues[order]
    major = eigenvectors[:, order[0]]
    if major[0] < 0 or (abs(major[0]) < 1e-9 and major[1] < 0):
        major = -major
    projections = centered @ major
    extent = float(np.percentile(projections, 95) - np.percentile(projections, 5))
    ratio = float(eigenvalues[0] / max(eigenvalues[1], 1e-9))
    image_angle = math.degrees(math.atan2(major[1], major[0]))
    bbox = [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())]
    return center, major, extent, ratio, image_angle, bbox


def project_registered(points: np.ndarray, width: int, height: int):
    z = points[:, 2]
    valid = np.isfinite(z) & (z > 0.01)
    u = np.full(len(points), -1, dtype=np.int32)
    v = np.full(len(points), -1, dtype=np.int32)
    # align_mode=true audit supports direct RGB-grid projection. Use RGB K only.
    u[valid] = np.rint(RGB_K[0, 0] * points[valid, 0] / z[valid] + RGB_K[0, 2]).astype(np.int32)
    v[valid] = np.rint(RGB_K[1, 1] * points[valid, 1] / z[valid] + RGB_K[1, 2]).astype(np.int32)
    valid &= (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u, v, valid


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True, type=Path)
    parser.add_argument("--rgb", required=True, type=Path)
    parser.add_argument("--height", required=True, type=float,
                        help="measured physical object height, metres")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--cloud-frame", default="depth_camera_link")
    parser.add_argument("--plane-threshold", type=float, default=0.003)
    parser.add_argument("--top-tolerance", type=float, default=0.004)
    parser.add_argument("--min-red-pixels", type=int, default=2000)
    parser.add_argument("--min-top-points", type=int, default=30)
    parser.add_argument("--min-depth-fraction", type=float, default=0.02)
    parser.add_argument("--max-height-error", type=float, default=0.006)
    parser.add_argument("--max-table-rms", type=float, default=0.004)
    parser.add_argument("--min-direction-ratio", type=float, default=1.05)
    parser.add_argument("--allow-low-confidence", action="store_true",
                        help="return zero even when grasp gates reject")
    args = parser.parse_args()

    if not 0.001 <= args.height <= 0.300:
        parser.error("--height must be in 0.001..0.300m")
    points = read_xyz(args.pcd)
    image = Image.open(args.rgb).convert("RGB")
    mask = largest_red_component(image)
    center_px, major_px, axis_extent_px, direction_ratio, image_angle, bbox = silhouette_geometry(mask)

    normal, d, heights, table_inliers, residuals = fit_table_plane(
        points, args.plane_threshold
    )
    u, v, projected = project_registered(points, image.width, image.height)
    red_points = np.zeros(len(points), dtype=bool)
    projected_indices = np.flatnonzero(projected)
    red_points[projected_indices] = mask[v[projected_indices], u[projected_indices]]
    top = (
        red_points
        & (heights >= args.height - args.top_tolerance)
        & (heights <= args.height + args.top_tolerance)
    )
    top_points = points[top]

    top_center = np.median(top_points, axis=0) if len(top_points) else np.full(3, np.nan)
    top_height_values = heights[top]
    top_height_median = float(np.median(top_height_values)) if len(top_points) else float("nan")
    top_height_mad = (
        float(np.median(np.abs(top_height_values - top_height_median)))
        if len(top_points) else float("nan")
    )

    top_center_from_rgb = intersect_height_plane(
        undistorted_ray(center_px), normal, d, args.height
    )
    physical_center = top_center_from_rgb + normal * (args.height / 2.0)

    # Convert image PCA axis into a 3-D axis on the top plane. The object axis
    # is 180-degree symmetric; sign is canonical only, not semantic front/back.
    half_axis_px = max(axis_extent_px * 0.25, 5.0)
    axis_a_px = center_px - major_px * half_axis_px
    axis_b_px = center_px + major_px * half_axis_px
    axis_a = intersect_height_plane(undistorted_ray(axis_a_px), normal, d, args.height)
    axis_b = intersect_height_plane(undistorted_ray(axis_b_px), normal, d, args.height)
    object_axis = axis_b - axis_a
    object_axis -= normal * float(object_axis @ normal)
    axis_norm = float(np.linalg.norm(object_axis))
    if axis_norm > 1e-9:
        object_axis /= axis_norm
    direction_camera_deg = math.degrees(math.atan2(object_axis[1], object_axis[0]))

    red_pixels = int(mask.sum())
    red_cloud_points = int(red_points.sum())
    top_count = int(top.sum())
    depth_fraction = red_cloud_points / max(red_pixels, 1)
    table_rms = float(np.sqrt(np.mean(residuals * residuals)))
    height_error = abs(top_height_median - args.height) if top_count else float("inf")

    position_reasons = []
    direction_reasons = []
    if red_pixels < args.min_red_pixels:
        position_reasons.append(f"red_pixels {red_pixels} < {args.min_red_pixels}")
    if top_count < args.min_top_points:
        position_reasons.append(f"top_points {top_count} < {args.min_top_points}")
    if depth_fraction < args.min_depth_fraction:
        position_reasons.append(
            f"depth_fraction {depth_fraction:.4f} < {args.min_depth_fraction:.4f}"
        )
    if height_error > args.max_height_error:
        position_reasons.append(
            f"top_height_error {height_error:.4f}m > {args.max_height_error:.4f}m"
        )
    if table_rms > args.max_table_rms:
        position_reasons.append(
            f"table_rms {table_rms:.4f}m > {args.max_table_rms:.4f}m"
        )
    if direction_ratio < args.min_direction_ratio:
        direction_reasons.append(
            f"direction_eigen_ratio {direction_ratio:.3f} < {args.min_direction_ratio:.3f}"
        )

    position_accepted = not position_reasons
    direction_accepted = not direction_reasons
    grasp_accepted = position_accepted and direction_accepted
    report = {
        "schema": "red-object-pose-v2",
        "frames": {
            "rgb_pixels": "rgb_camera_link",
            "geometry": args.cloud_frame,
            "output_center": args.cloud_frame,
            "registration_semantics": (
                "align_mode=true; cloud projected directly to RGB grid with RGB intrinsics; "
                "no extra depth-to-RGB TF"
            ),
        },
        "inputs": {
            "pcd": str(args.pcd),
            "rgb": str(args.rgb),
            "known_height_m": args.height,
        },
        "rgb": {
            "component_pixels": red_pixels,
            "component_center_px": center_px.tolist(),
            "bbox_xyxy_px": bbox,
            "major_axis_px": major_px.tolist(),
            "major_axis_image_deg": image_angle,
            "direction_eigen_ratio": direction_ratio,
        },
        "depth": {
            "raw_points": int(len(points)),
            "projected_points": int(projected.sum()),
            "red_cloud_points": red_cloud_points,
            "red_depth_fraction": depth_fraction,
            "top_points": top_count,
            "top_height_median_m": top_height_median,
            "top_height_mad_m": top_height_mad,
            "top_bbox_min_m": top_points.min(axis=0).tolist() if top_count else [],
            "top_bbox_max_m": top_points.max(axis=0).tolist() if top_count else [],
            "sparse_observed_top_center_m": top_center.tolist(),
        },
        "table": {
            "normal": normal.tolist(),
            "d": d,
            "inlier_points": int(table_inliers.sum()),
            "inlier_fraction": float(table_inliers.mean()),
            "rms_m": table_rms,
        },
        "pose": {
            "top_center_m": top_center_from_rgb.tolist(),
            "center_m": physical_center.tolist(),
            "axis_camera": object_axis.tolist(),
            "axis_camera_deg_xy": direction_camera_deg,
            "axis_is_180deg_symmetric": True,
        },
        # Compatibility with older scripts.
        "red_component_pixels": red_pixels,
        "rgb_component_center_px": center_px.tolist(),
        "top_points": top_count,
        "table_normal": normal.tolist(),
        "rgb_ray_top_center_m": top_center_from_rgb.tolist(),
        "known_height_m": args.height,
        "estimated_physical_center_m": physical_center.tolist(),
        "quality": {
            "position_accepted": position_accepted,
            "direction_accepted": direction_accepted,
            "grasp_accepted": grasp_accepted,
            "position_rejection_reasons": position_reasons,
            "direction_rejection_reasons": direction_reasons,
            "temporal_validation": "not_available_single_frame",
        },
        "servo_command_sent": False,
    }

    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    overlay = image.copy()
    draw = ImageDraw.Draw(overlay)
    draw.rectangle(tuple(bbox), outline="yellow", width=2)
    draw.ellipse((center_px[0]-3, center_px[1]-3, center_px[0]+3, center_px[1]+3), fill="cyan")
    draw.line((float(axis_a_px[0]), float(axis_a_px[1]),
               float(axis_b_px[0]), float(axis_b_px[1])), fill="orange", width=3)
    for index in np.flatnonzero(top):
        draw.point((int(u[index]), int(v[index])), fill="lime")
    draw.text((8, 8), f"pose={'PASS' if grasp_accepted else 'REJECT'} top={top_count} depth={depth_fraction:.3f}", fill="white")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    overlay.save(args.output)

    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"saved overlay: {args.output}")
    print(f"saved report: {args.report}")
    if grasp_accepted or args.allow_low_confidence:
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
