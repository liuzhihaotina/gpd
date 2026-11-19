#!/usr/bin/env python3
"""Depth-only tabletop segmentation; no RGB, size prior, ROS or motion.

A dominant plane is a support candidate, not a verified table. Clusters are
visible surfaces, not complete objects or physically validated grasp centers.
Offline NPZ input needs only 'points'. All execution gates remain closed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def validate_points(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('expected Nx3 metric camera-frame points')
    return points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0.01)]


def fit_support(points, threshold=0.003, seed=17, iterations=200):
    if not np.isfinite(threshold) or threshold <= 0:
        raise ValueError('invalid plane threshold')
    if len(points) < 1000:
        raise ValueError('too few points for support plane')
    rng = np.random.default_rng(seed)
    sample = points[rng.choice(len(points), min(len(points), 20000), replace=False)]
    best, count = None, 0
    for _ in range(iterations):
        q = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(q[1]-q[0], q[2]-q[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -normal @ q[0]
        inside = np.abs(sample @ normal + d) < threshold
        if inside.sum() > count:
            best, count = inside, int(inside.sum())
    if best is None or count < 1000:
        raise ValueError('support plane fit failed')
    inliers = sample[best]
    center = inliers.mean(0)
    _, singular, vh = np.linalg.svd(inliers-center, full_matrices=False)
    if singular[1] < 1e-5:
        raise ValueError('degenerate support geometry')
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = float(-normal @ center)
    # Camera origin is on object side; positive height points toward camera.
    if d > 0:
        normal, d = -normal, -d
    residual = sample @ normal + d
    inside = np.abs(residual) < threshold
    rms = float(np.sqrt(np.mean(residual[inside]**2)))
    fraction = float(inside.mean())
    if rms > 0.002 or fraction < 0.6 or abs(d) < 0.01:
        raise ValueError('dominant plane quality rejected')
    return normal, d, rms, fraction


def voxel_components(points, voxel=0.004, min_points=20):
    """26-connected occupied voxels. Connectivity tolerance is grid-dependent."""
    if not np.isfinite(voxel) or voxel <= 0 or min_points < 1:
        raise ValueError('invalid clustering parameters')
    if len(points) == 0:
        return []
    keys = np.floor(points/voxel).astype(np.int64)
    unique, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    lookup = {tuple(key): i for i, key in enumerate(unique)}
    labels = np.full(len(unique), -1, dtype=int)
    totals = []
    for start in range(len(unique)):
        if labels[start] >= 0:
            continue
        label = len(totals)
        labels[start] = label
        stack, total = [start], 0
        while stack:
            i = stack.pop()
            total += int(counts[i])
            x, y, z = map(int, unique[i])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        j = lookup.get((x+dx, y+dy, z+dz))
                        if j is not None and labels[j] < 0:
                            labels[j] = label
                            stack.append(j)
        totals.append(total)
    point_labels = labels[inverse]
    return [np.flatnonzero(point_labels == label)
            for label, total in enumerate(totals) if total >= min_points]


def table_basis(normal):
    x = np.array([1., 0., 0.])
    x -= normal * (x @ normal)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(normal, [0., 1., 0.])
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(normal, x)))


def audit(points, voxel=0.004, height_min=0.005, seed=17):
    if not np.isfinite(height_min) or height_min < 0.004:
        raise ValueError('height threshold must be >=4mm above plane noise')
    if not 0.001 <= voxel <= 0.010:
        raise ValueError('voxel must be 1..10mm')
    points = validate_points(points)
    normal, d, rms, fraction = fit_support(points, seed=seed)
    heights = -(points @ normal+d)
    # No upper bound based on known object height. Robot/fixtures may remain.
    above = heights >= height_min
    surface = points[above]
    components = voxel_components(surface, voxel)
    basis = table_basis(normal)
    records, groups = [], []
    for ids in components:
        q = surface[ids]
        hs = heights[above][ids]
        tangent = q @ basis
        records.append({
            'visible_point_count': len(q),
            'visible_surface_median_camera_m': np.median(q, axis=0).tolist(),
            'visible_bbox_camera_m': [q.min(0).tolist(), q.max(0).tolist()],
            'visible_spans_camera_m': np.ptp(q, axis=0).tolist(),
            'visible_tangent_spans_m': np.ptp(tangent, axis=0).tolist(),
            'observed_height_percentiles_m': np.percentile(hs, [0, 2, 50, 98, 100]).tolist(),
            'voxel_count': len(np.unique(np.floor(q/voxel).astype(int), axis=0)),
            'is_verified_object': False, 'is_grasp_center': False,
        })
        groups.append(q)
    order = sorted(range(len(records)), key=lambda i: records[i]['visible_point_count'], reverse=True)
    records = [dict(cluster_index=j, **records[i]) for j, i in enumerate(order)]
    groups = [groups[i] for i in order]
    report = {
        'schema': 'depth-first-tabletop-cluster-audit-v1',
        'metric_camera_point_count': len(points),
        'support_candidate': {'normal_away_from_camera': normal.tolist(), 'plane_d_m': d,
                              'rms_m': rms, 'inlier_fraction': fraction,
                              'identity_verified_as_table': False},
        'algorithm_parameters': {'voxel_size_m': voxel, 'height_min_m': height_min,
                                 'minimum_cluster_points': 20, 'seed': seed,
                                 'connectivity': '26-adjacent occupied voxels; not Euclidean radius'},
        'above_plane_points': len(surface),
        'unclustered_small_component_points': len(surface)-sum(len(q) for q in groups),
        'clusters': records, 'selected_target_index': None,
        'rgb_unused': True, 'color_threshold_used': False,
        'user_size_prior_used': False, 'user_height_prior_used': False,
        'execution_allowed': False, 'servo_command_sent': False, 'grasp_ready': False,
        'limitations': ['dominant plane identity not independently verified',
                        'robot and fixture self-masks/workspace not validated',
                        'cluster ranking by point count is not target selection',
                        'visible extents are not complete object dimensions',
                        'grid connectivity may split sparse surfaces or join nearby objects',
                        'no grasp contact, TCP, gripper clearance or force authorization'],
    }
    return report, groups


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--capture', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--voxel-mm', type=float, default=4.)
    ap.add_argument('--height-min-mm', type=float, default=5.)
    args = ap.parse_args()
    if args.output.exists() or args.output.with_suffix('.npz').exists():
        ap.error('refuse overwrite')
    with np.load(args.capture, allow_pickle=False) as z:
        # Deliberately access only points; RGB/mask fields cannot affect result.
        report, groups = audit(z['points'], args.voxel_mm/1000, args.height_min_mm/1000)
    report['source_capture'] = str(args.capture.resolve())
    report['source_sha256'] = hashlib.sha256(args.capture.read_bytes()).hexdigest()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output.with_suffix('.npz'), **{'cluster_'+str(i): q for i, q in enumerate(groups)})
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
