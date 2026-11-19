#!/usr/bin/env python3
"""Offline unknown-height estimate from unconstrained synchronized depth audit.

Uses support plane plus elevated red-cloud points. No object-height prior and no
servo publisher. Result is diagnostic; it is not an execution-ready plan until
independent validation passes.
"""
from __future__ import annotations
import argparse, json, math
from pathlib import Path
import numpy as np


def fit_plane(points: np.ndarray):
    center = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points - center, full_matrices=False)
    normal = vh[-1]
    normal /= max(np.linalg.norm(normal), 1e-12)
    d = -float(normal @ center)
    return normal, d


def ray_from_pixel(pixel, K, D):
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    xd, yd = (pixel[0] - cx) / fx, (pixel[1] - cy) / fy
    x, y = float(xd), float(yd)
    k1, k2, p1, p2, k3 = list(D[:5]) + [0.0] * max(0, 5 - len(D))
    for _ in range(10):
        r2 = x*x + y*y
        radial = 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
        dx = 2*p1*x*y + p2*(r2 + 2*x*x)
        dy = p1*(r2 + 2*y*y) + 2*p2*x*y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return np.array([x, y, 1.0])


def intersect(ray, normal, d):
    scale = -d / float(normal @ ray)
    if scale <= 0:
        raise ValueError('plane intersection behind camera')
    return ray * scale


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--report', required=True, type=Path)
    ap.add_argument('--npz', required=True, type=Path)
    ap.add_argument('--output', required=True, type=Path)
    ap.add_argument('--min-top-height-mm', type=float, default=15.0)
    args = ap.parse_args()
    report = json.loads(args.report.read_text())
    data = np.load(args.npz)
    points = np.asarray(data['xyz'], dtype=float)
    table_normal = np.asarray(data['plane_normal'], dtype=float)
    table_d = float(data['plane_d_m'])
    heights = -(points @ table_normal + table_d)
    top = np.isfinite(heights) & (heights >= args.min_top_height_mm / 1000.0)
    top_points = points[top]
    if len(top_points) < 30:
        raise SystemExit(f'not enough elevated points: {len(top_points)}')
    top_normal, top_d = fit_plane(top_points)
    if top_normal @ table_normal < 0:
        top_normal, top_d = -top_normal, -top_d
    # RGB center ray intersects top plane without assuming object height.
    sample = report['samples'][0]
    info = report['camera_info']['rgb_info']
    ray = ray_from_pixel(sample['rgb_center_px'], info['K'], info['D'])
    top_center = intersect(ray, top_normal, top_d)
    # Measure that 3-D top point against support plane. This handles small
    # nonparallel support/top-plane fits better than subtracting plane d values.
    table_height_on_top = -float(table_normal @ top_center + table_d)
    center = top_center - table_normal * (table_height_on_top / 2.0)
    top_residuals = top_points @ top_normal + top_d
    result = {
        'schema': 'unknown-height-top-plane-diagnostic-v1',
        'source_report': str(args.report),
        'source_npz': str(args.npz),
        'object_height_prior_used': False,
        'support_plane_normal': table_normal.tolist(),
        'support_plane_d_m': table_d,
        'top_plane_normal': top_normal.tolist(),
        'top_plane_d_m': float(top_d),
        'top_points': int(len(top_points)),
        'top_height_m': float(table_height_on_top),
        'top_height_mm': float(table_height_on_top * 1000.0),
        'top_plane_rms_mm': float(np.sqrt(np.mean(top_residuals ** 2)) * 1000.0),
        'top_to_support_height_at_rgb_center_mm': float(table_height_on_top * 1000.0),
        'top_plane_height_percentiles_mm': np.percentile(heights[top], [0, 10, 50, 90, 100]).tolist(),
        'rgb_center_px': sample['rgb_center_px'],
        'top_center_camera_m': top_center.tolist(),
        'object_center_camera_m': center.tolist(),
        'quality': {
            'accepted_for_diagnostic': bool(
                len(top_points) >= 100 and table_height_on_top > 0.005
                and table_height_on_top < 0.10
                and np.sqrt(np.mean(top_residuals ** 2)) < 0.004
            ),
            'execution_ready': False,
            'reason': 'diagnostic only; direction, center and height need independent validation',
        },
        'servo_command_sent': False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
