#!/usr/bin/env python3
"""Offline single-view orange geometry audit; never ROS/SSH/motion.

No supplied object dimensions or sphere/ellipsoid fit. Hypothesis envelopes
show sensitivity, not confidence intervals or complete 3D shape guarantees.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from sample_online_orange_object_pose import largest, project, rays, intersect, tangent_axes


PROFILES = {
    'strict': (100., 35., 1.12, 1.10, 45.),
    'shadow': (60., 30., 1.08, 1.05, 30.),
    'broad': (45., 20., 1.03, 1.02, 22.),
}


def fill_internal_holes(mask):
    """Fill enclosed background only; never convex-hull bridge external gaps."""
    mask = np.asarray(mask, dtype=bool)
    height, width = mask.shape
    exterior = np.zeros_like(mask)
    stack = []
    for y in (0, height-1):
        for x in range(width):
            if not mask[y, x] and not exterior[y, x]:
                exterior[y, x] = True
                stack.append((y, x))
    for x in (0, width-1):
        for y in range(height):
            if not mask[y, x] and not exterior[y, x]:
                exterior[y, x] = True
                stack.append((y, x))
    while stack:
        y, x = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y+dy, x+dx
            if 0 <= ny < height and 0 <= nx < width and not mask[ny, nx] and not exterior[ny, nx]:
                exterior[ny, nx] = True
                stack.append((ny, nx))
    return ~exterior


def masks_from_rgb(rgb):
    rgb = np.asarray(rgb)
    if rgb.ndim != 3 or rgb.shape[2] != 3 or not np.isfinite(rgb).all():
        raise ValueError('invalid RGB image')
    r, g, b = rgb.astype(float).transpose(2, 0, 1)
    profiles = {}
    for name, (rmin, gmin, rg, gb, rb) in PROFILES.items():
        raw = (r > rmin) & (g > gmin) & (b < 150) & (r > rg*g) & (g > gb*b) & (r-b > rb)
        component = largest(raw)
        yy, xx = np.where(component)
        if len(xx) < 200:
            raise ValueError(name + ': insufficient connected color evidence')
        if min(xx.min(), yy.min()) <= 1 or xx.max() >= rgb.shape[1]-2 or yy.max() >= rgb.shape[0]-2:
            raise ValueError(name + ': truncated silhouette')
        filled = fill_internal_holes(component)
        if filled.sum() / component.sum() > 1.5:
            raise ValueError(name + ': excessive unsupported hole completion')
        profiles[name] = (component, filled)
    # All thresholds must describe the same target, not switch to another blob.
    strict = profiles['strict'][0]
    for name, (component, _) in profiles.items():
        if np.count_nonzero(strict & component) / strict.sum() < .9:
            raise ValueError(name + ': target identity changed across thresholds')
    return profiles


def width_and_center(points, directions):
    values = np.asarray(points) @ np.asarray(directions)
    low, high = np.min(values, axis=0), np.max(values, axis=0)
    return high-low, (low+high)/2


def audit(rgb, points, K, D, normal, d):
    points = np.asarray(points, dtype=float)
    normal = np.asarray(normal, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 1000
            or not np.isfinite(points).all() or not np.isfinite(normal).all()
            or normal.shape != (3,) or abs(np.linalg.norm(normal)-1) > 1e-5
            or not np.isfinite(d) or d >= 0):
        raise ValueError('invalid source geometry')
    profiles = masks_from_rgb(rgb)
    basis = tangent_axes(normal)
    height, width = rgb.shape[:2]
    u, v, valid = project(points, K, D, width, height)
    signed_height = -(points @ normal + d)
    records, all_centers, all_spans = [], [], []
    # Same angular grid for all hypotheses; ranks projected opening width only.
    angles = np.deg2rad(np.arange(0, 180, 5))
    directions = basis @ np.vstack((np.cos(angles), np.sin(angles)))
    all_widths = []
    layers = []
    for name, (component, mask) in profiles.items():
        yy, xx = np.where(mask)
        inside = np.zeros(len(points), bool)
        ids = np.flatnonzero(valid)
        inside[ids] = mask[v[ids], u[ids]]
        selected = inside & (signed_height > .004)
        q = points[selected]
        if len(q) < 100:
            raise ValueError(name + ': insufficient target depth')
        top = float(np.percentile(signed_height[selected], 98))
        if not .004 < top < -d:
            raise ValueError(name + ': invalid measured height')
        occupied = np.unique(v[selected]*width+u[selected])
        center_px = np.array([[xx.mean(), yy.mean()]])
        pixel_rays = rays(np.column_stack((xx, yy)), K, D)
        hypotheses = []
        for fraction in (0., .5, 1.):
            surface_height = top*fraction
            silhouette = intersect(pixel_rays, normal, d, surface_height)
            center = intersect(rays(center_px, K, D), normal, d, surface_height)[0]
            spans = np.ptp(silhouette @ basis, axis=0)
            openings, _ = width_and_center(silhouette, directions)
            all_widths.append(openings)
            all_centers.append(center)
            all_spans.append(spans)
            hypotheses.append({'height_fraction_of_observed_top': fraction,
                               'center_ray_intersection_camera_m': center.tolist(),
                               'apparent_tangent_spans_m': spans.tolist()})
        hull_xy = q @ basis
        # Depth spread across image quadrants exposes one-sided sparse patches.
        midx, midy = xx.mean(), yy.mean()
        quadrants = []
        for right, bottom in ((False, False), (True, False), (False, True), (True, True)):
            region = mask & ((np.indices(mask.shape)[1] >= midx) == right) & ((np.indices(mask.shape)[0] >= midy) == bottom)
            denominator = int(region.sum())
            covered = int(np.count_nonzero(region.ravel()[occupied]))
            quadrants.append({'right': right, 'bottom': bottom,
                              'unique_depth_pixels': covered, 'silhouette_pixels': denominator,
                              'depth_pixel_fraction': covered/max(denominator, 1)})
        records.append({
            'profile': name, 'raw_color_pixels': int(component.sum()),
            'filled_pixels': int(mask.sum()), 'hole_fill_pixels': int(mask.sum()-component.sum()),
            'bbox_xyxy': [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
            'silhouette_centroid_px': center_px[0].tolist(),
            'observed_top_height_m': top, 'target_depth_points': len(q),
            'unique_depth_fraction': float(len(occupied)/mask.sum()),
            'depth_image_quadrants': quadrants,
            'visible_surface_spans_m': np.ptp(hull_xy, axis=0).tolist(),
            'visible_surface_height_percentiles_m': np.percentile(signed_height[selected], [0, 5, 50, 95, 98, 100]).tolist(),
            'height_plane_hypotheses': hypotheses,
        })
        layers.append((name, component, mask, selected))
    centers, spans, widths = np.array(all_centers), np.array(all_spans), np.array(all_widths)
    # Choose diagnostic axis with smallest worst-case projected width over all
    # threshold/height hypotheses. No claim of real opposing contact surfaces.
    index = int(np.argmin(np.max(widths, axis=0)))
    required_interval = [float(widths[:, index].min()), float(widths[:, index].max())]
    result = {
        'schema': 'orange-single-view-geometry-audit-v1',
        'threshold_profiles': records,
        'hypothesis_envelope': {
            'interpretation': 'threshold/height-plane sensitivity only; NOT statistical confidence or guaranteed object bounds',
            'center_camera_min_m': centers.min(0).tolist(),
            'center_camera_max_m': centers.max(0).tolist(),
            'center_camera_component_range_m': np.ptp(centers, axis=0).tolist(),
            'apparent_spans_min_m': spans.min(0).tolist(),
            'apparent_spans_max_m': spans.max(0).tolist(),
        },
        'diagnostic_opening_axis': {
            'axis_angle_in_camera_table_tangent_basis_deg': float(np.rad2deg(angles[index])),
            'axis_camera': directions[:, index].tolist(),
            'projected_width_hypothesis_range_m': required_interval,
            'jaw_clearance_margin_applied': False,
            'opposing_contact_surfaces_verified': False,
            'usable_gripper_opening_verified': False,
            'center_and_TCP_verified': False,
            'gentle_contact_stop_verified': False,
            'is_robot_target': False,
        },
        'user_size_prior_used': False, 'user_height_prior_used': False,
        'shape_completion_assumed': False,
        'execution_allowed': False, 'servo_command_sent': False,
        'grasp_ready': False,
        'blocking_reasons': ['single-view surfaces incomplete',
                             'threshold and perspective shift center/width estimates',
                             'registration and absolute geometry not independently verified',
                             'gripper opening, TCP, and gentle contact stop not verified'],
    }
    return result, layers


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.output.with_suffix('.png').exists():
        parser.error('refuse to overwrite audit artifacts')
    with np.load(args.capture, allow_pickle=False) as capture:
        report, layers = audit(capture['rgb'], capture['points'], capture['K'], capture['D'],
                               capture['table_normal'], float(capture['table_d']))
        rgb = capture['rgb']
        panels = []
        # RGB evidence and projected measured depth coverage for each threshold.
        for name, component, mask, selected in layers:
            image = rgb.copy()
            image[mask] = (.65*image[mask] + .35*np.array([0, 255, 0])).astype(np.uint8)
            p = capture['points'][selected]
            u, v, valid = project(p, capture['K'], capture['D'], rgb.shape[1], rgb.shape[0])
            image[v[valid], u[valid]] = [255, 0, 255]
            panel = Image.fromarray(image)
            ImageDraw.Draw(panel).text((8, 8), name+' / green=silhouette magenta=depth', fill='black')
            panels.append(panel)
    report['source_capture'] = str(args.capture.resolve())
    report['source_sha256'] = hashlib.sha256(args.capture.read_bytes()).hexdigest()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    montage = Image.new('RGB', (rgb.shape[1]*len(panels), rgb.shape[0]))
    for i, panel in enumerate(panels):
        montage.paste(panel, (i*rgb.shape[1], 0))
    montage.save(args.output.with_suffix('.png'))
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
