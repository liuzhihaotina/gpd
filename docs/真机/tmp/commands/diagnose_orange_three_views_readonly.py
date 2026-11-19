#!/usr/bin/env python3
"""Offline diagnostic for three depth-only views; no motion or authorization."""
from __future__ import annotations
import argparse, json, hashlib
from pathlib import Path
import numpy as np
import yaml
from register_orange_views_readonly import icp, downsample

POSES = [
    [0.13112335668766778, 0.0, 0.10164082547783326, 0.8763066800438637, 0.0, 0.48175367410171527, 0.0],
    [0.130074745918039, 0.0, 0.11258826954570453, 0.8957117602394129, 0.0, 0.4446351791849277, 0.0],
    [0.14623566427870746, 0.0, 0.12653800007224136, 0.9218631515885004, 0.0, 0.38751558645210304, 0.0],
]


def pose_matrix(v):
    x, y, z, w, qx, qy, qz = np.asarray(v, float)
    n = np.linalg.norm([w, qx, qy, qz])
    w, qx, qy, qz = np.array([w, qx, qy, qz]) / n
    R = np.array([
        [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*w), 2*(qx*qz+qy*w)],
        [2*(qx*qy+qz*w), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*w)],
        [2*(qx*qz-qy*w), 2*(qy*qz+qx*w), 1-2*(qx*qx+qy*qy)],
    ])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [x, y, z]
    return T


def load_view(path, T):
    z = np.load(path, allow_pickle=False)
    main = []
    small = []
    for key in sorted(z.files):
        if key.startswith('cluster_') and key.endswith('_0'):
            main.append(np.asarray(z[key], float))
        elif key.startswith('cluster_') and key.endswith('_1'):
            small.append(np.asarray(z[key], float))
    if not main:
        raise ValueError(f'{path}: no main clusters')
    def transform(p): return (T[:3, :3] @ p.T).T + T[:3, 3]
    main = transform(np.vstack(main))
    small = transform(np.vstack(small)) if small else np.empty((0, 3))
    return main, small


def center_bbox(p):
    lo, hi = np.percentile(p, [2, 98], axis=0)
    return {'count': len(p), 'median_m': np.median(p, 0).tolist(),
            'bbox_percentile_m': (hi-lo).tolist(), 'lo_m': lo.tolist(), 'hi_m': hi.tolist()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--first', type=Path, required=True)
    ap.add_argument('--second', type=Path, required=True)
    ap.add_argument('--third', type=Path, required=True)
    ap.add_argument('--camera-info', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists() or args.output.with_suffix('.npz').exists():
        ap.error('refuse overwrite')
    config = yaml.safe_load(args.camera_info.read_text())
    hand = np.asarray(config['hand2cam_tf_matrix'], float)
    if hand.shape != (4, 4): raise SystemExit('invalid hand-eye shape')
    paths = [args.first, args.second, args.third]
    views = []
    for path, pose in zip(paths, POSES):
        T = pose_matrix(pose) @ hand
        views.append(load_view(path, T))
    names = ['home', 'id5_620', 'id3_140']
    report = {'schema': 'orange-three-view-diagnostic-v1', 'rgb_used': False,
              'color_threshold_used': False, 'user_size_prior_used': False,
              'user_height_prior_used': False, 'servo_command_sent': False,
              'execution_allowed': False, 'grasp_ready': False,
              'views': {}, 'pairwise_icp': {},
              'limitations': ['relative ICP can align different partial surfaces',
                              'hand-eye absolute error remains unknown',
                              'small clusters are not assigned to an object',
                              'no grasp center/TCP/contact model']}
    for name, (main_points, small_points) in zip(names, views):
        item = {'main_visible_surface': center_bbox(main_points),
                'small_cluster': center_bbox(small_points) if len(small_points) else None}
        if len(small_points):
            item['small_to_main_center_distance_m'] = float(
                np.linalg.norm(np.median(small_points, 0)-np.median(main_points, 0)))
        report['views'][name] = item
    for i in range(3):
        for j in range(i+1, 3):
            a = views[i][0]; b = views[j][0]
            key = names[i]+'__'+names[j]
            result = icp(b, a, voxel=.004, iterations=30, trim=.75, max_pair=.015)
            T = result.pop('transform_source_to_target')
            result.pop('registered_source', None); result.pop('target', None)
            report['pairwise_icp'][key] = {
                **result, 'source_view': names[j], 'target_view': names[i],
                'relative_transform_source_to_target': T,
                'diagnostic_only': True, 'accepted_for_calibration': False,
            }
    report['source_sha256'] = [hashlib.sha256(p.read_bytes()).hexdigest() for p in paths]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
