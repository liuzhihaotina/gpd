#!/usr/bin/env python3
"""Offline D435i local support-plane/surface diagnostic; no height prior."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw


def fit_plane(points, threshold=0.004, seed=17):
    points = points[np.isfinite(points).all(1)]
    if len(points) < 100:
        raise ValueError('too few support points')
    rng = np.random.default_rng(seed)
    sample = points[rng.choice(len(points), min(len(points), 30000), replace=False)]
    best = None
    best_count = -1
    for _ in range(800):
        q = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(q[1] - q[0], q[2] - q[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -float(n @ q[0])
        count = int((np.abs(sample @ n + d) < threshold).sum())
        if count > best_count:
            best, best_count = (n, d), count
    if best is None:
        raise ValueError('RANSAC failed')
    n, d = best
    inliers = np.abs(points @ n + d) < threshold
    center = points[inliers].mean(0)
    _, _, vh = np.linalg.svd(points[inliers] - center, full_matrices=False)
    n = vh[-1]
    n /= np.linalg.norm(n)
    d = -float(n @ center)
    if n[2] < 0:
        n, d = -n, -d
    residuals = points[inliers] @ n + d
    return n, d, inliers, residuals


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input-dir', required=True, type=Path)
    ap.add_argument('--output', required=True, type=Path)
    args = ap.parse_args()
    z = np.load(args.input_dir / 'synchronized_frame.npz')
    report = json.loads((args.input_dir / 'report.json').read_text())
    depth = z['depth_m']
    rgb = z['rgb'].copy()
    mask = z['red_mask'].astype(bool)
    row = report['samples'][0]
    x0, y0, x1, y1 = row['red_bbox_xyxy_px']
    info = report['camera_info']['rgb_info']
    K = np.asarray(info['K'], dtype=float).reshape(3, 3)
    yy, xx = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth > 0)
    X = (xx - K[0, 2]) * depth / K[0, 0]
    Y = (yy - K[1, 2]) * depth / K[1, 1]
    points = np.stack((X, Y, depth), axis=-1)

    # Temporary camera view: table is visible left and right of the cube.
    # Use only lateral regions, excluding cube bbox plus a 10 px margin.
    lateral = (((xx >= max(0, x0 - 100)) & (xx < max(0, x0 - 10))) |
               ((xx > min(depth.shape[1] - 1, x1 + 10)) &
                (xx <= min(depth.shape[1] - 1, x1 + 100))))
    support_region = lateral & (yy >= max(0, y0 - 20)) & valid
    support = points[support_region].reshape(-1, 3)
    normal, d, inliers, residuals = fit_plane(support)
    surface = points[mask & valid].reshape(-1, 3)
    signed = surface @ normal + d
    # Sign is arbitrary; choose object side by the larger separated population.
    side = signed < 0
    if side.sum() < len(side) / 2:
        signed = -signed
        normal, d = -normal, -d
    object_side = signed < -0.005
    # Pixel components for the local surface evidence.
    surface_pixels = mask & valid & (np.zeros(mask.shape, bool))
    valid_surface_pixels = mask & valid
    surface_side_pixels = valid_surface_pixels & (points[:, :, :] @ normal + d < -0.005)
    # A simple connected-component count on side pixels.
    seen = np.zeros(mask.shape, bool)
    components = []
    for sy, sx in zip(*np.where(surface_side_pixels)):
        if seen[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        seen[sy, sx] = True
        count = 0
        while stack:
            y, x = stack.pop()
            count += 1
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if (0 <= ny < mask.shape[0] and 0 <= nx < mask.shape[1]
                        and surface_side_pixels[ny, nx] and not seen[ny, nx]):
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        components.append(count)
    result = {
        'schema': 'd435i-local-surface-diagnostic-v1',
        'input_dir': str(args.input_dir),
        'support_selection': 'lateral table regions around detected red bbox',
        'object_height_prior_used': False,
        'support_points': int(len(support)),
        'support_inliers': int(inliers.sum()),
        'support_plane_rms_mm': float(np.sqrt(np.mean(residuals ** 2)) * 1000),
        'support_plane_normal_camera': normal.tolist(),
        'red_valid_surface_points': int(len(surface)),
        'red_signed_separation_mm_percentiles': np.percentile(
            signed * 1000, [0, 10, 50, 90, 100]).tolist(),
        'red_points_over_5mm_from_support': int(object_side.sum()),
        'red_fraction_over_5mm_from_support': float(object_side.mean()),
        'surface_pixel_components_over_5mm': sorted(components, reverse=True)[:10],
        'execution_ready': False,
        'servo_command_sent': False,
    }
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    overlay = Image.fromarray(rgb)
    draw = ImageDraw.Draw(overlay)
    for y, x in zip(*np.where(surface_side_pixels)):
        draw.point((int(x), int(y)), fill=(0, 255, 0))
    draw.rectangle((x0, y0, x1, y1), outline='yellow', width=2)
    draw.text((8, 8), 'green=red-mask surface >5mm from local support',
              fill='white', stroke_width=2, stroke_fill='black')
    overlay.save(args.output.parent / 'local_surface_overlay.png')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
