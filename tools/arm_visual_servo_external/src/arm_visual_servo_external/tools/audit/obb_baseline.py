#!/usr/bin/env python3
"""Offline PCD -> table plane -> cluster -> OBB baseline.

No ROS, camera, serial or robot. Reads local PCD files only. The OBB is in the
cloud frame and cannot authorize motion or a grasp.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from arm_visual_servo_external.vision.object_geometry import (
    analyze_cloud,
    read_pcd_xyz,
    select_target_row,
)


def run_one(path: Path, args) -> dict:
    points, read_meta = read_pcd_xyz(
        path, depth_min=args.depth_min, depth_max=args.depth_max)
    result = analyze_cloud(
        points,
        plane_threshold=args.plane_thresh,
        plane_iterations=args.plane_iters,
        voxel=args.voxel,
        min_points=args.min_points,
        min_height=args.min_height,
        max_height=args.max_height,
        max_object_size=args.max_object_size,
        selection_min_height=args.selection_min_height,
        select=args.select,
        index=args.index,
        seed=args.seed,
    )
    result['input'] = read_meta
    target_requested = args.target_seed is not None or args.target_roi is not None
    if target_requested:
        if args.camera_k is None:
            raise ValueError('--camera-k is required with --target-seed/--target-roi')
        rows = result.get('clusters') or []
        chosen, selection = select_target_row(
            rows, args.camera_k,
            seed_uv=args.target_seed, roi_uv=args.target_roi,
            max_seed_distance_px=args.target_max_distance_px,
            min_roi_overlap=args.target_min_roi_overlap,
        )
        result['selection'] = selection
        if chosen is None:
            result['status'] = 'TARGET_NOT_FOUND'
            result['selected'] = None
        else:
            result['selected'] = chosen
    result['parameters'] = {
        'plane_thresh': args.plane_thresh,
        'plane_iters': args.plane_iters,
        'voxel': args.voxel,
        'min_points': args.min_points,
        'min_height': args.min_height,
        'max_height': args.max_height,
        'max_object_size': args.max_object_size,
        'selection_min_height': args.selection_min_height,
        'select': args.select,
        'index': args.index,
        'seed': args.seed,
        'camera_k': args.camera_k,
        'target_seed': args.target_seed,
        'target_roi': args.target_roi,
        'target_max_distance_px': args.target_max_distance_px,
        'target_min_roi_overlap': args.target_min_roi_overlap,
    }
    return result


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('pcd', nargs='+', type=Path)
    ap.add_argument('--output-dir', type=Path, required=True)
    ap.add_argument('--depth-min', type=float, default=0.05)
    ap.add_argument('--depth-max', type=float, default=1.5)
    ap.add_argument('--plane-thresh', type=float, default=0.006)
    ap.add_argument('--plane-iters', type=int, default=500)
    ap.add_argument('--voxel', type=float, default=0.012)
    ap.add_argument('--min-points', type=int, default=20)
    ap.add_argument('--min-height', type=float, default=0.004)
    ap.add_argument('--max-height', type=float, default=0.120)
    ap.add_argument('--max-object-size', type=float, default=0.120)
    ap.add_argument('--selection-min-height', type=float, default=0.008,
                    help='minimum observed top height for selection; set lower for thin objects')
    ap.add_argument('--select', choices=('best', 'largest', 'nearest', 'index'), default='best',
                    help='fallback selection when no target seed/ROI is supplied')
    ap.add_argument('--index', type=int, default=0)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--camera-k', nargs=4, type=float,
                    metavar=('FX', 'FY', 'CX', 'CY'),
                    help='camera intrinsics in pixels; required for target selection')
    ap.add_argument('--target-seed', nargs=2, type=float, metavar=('U', 'V'),
                    help='target pixel seed; select the OBB whose projected top contains it')
    ap.add_argument('--target-roi', nargs=4, type=float,
                    metavar=('U0', 'V0', 'U1', 'V1'),
                    help='target pixel ROI; select the OBB with the strongest top overlap')
    ap.add_argument('--target-max-distance-px', type=float, default=45.0,
                    help='max seed-to-top-center fallback distance')
    ap.add_argument('--target-min-roi-overlap', type=float, default=0.05,
                    help='minimum ROI overlap ratio for target selection')
    args = ap.parse_args(argv)
    if args.target_seed is not None and args.target_roi is not None:
        ap.error('use either --target-seed or --target-roi, not both')
    if (args.target_seed is not None or args.target_roi is not None) and args.camera_k is None:
        ap.error('--camera-k is required with --target-seed/--target-roi')
    if args.camera_k is not None and (args.camera_k[0] <= 0 or args.camera_k[1] <= 0):
        ap.error('--camera-k fx/fy must be positive')
    if not 0 < args.depth_min < args.depth_max:
        ap.error('invalid depth range')
    if not 0 < args.min_height < args.max_height:
        ap.error('invalid height range')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary = {'schema': 'object-obb-baseline-run-v1', 'results': [],
               'robot_contacted': False, 'motion_sent': False}
    for path in args.pcd:
        result = run_one(path, args)
        name = path.stem + '.json'
        (args.output_dir / name).write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
        selected = result.get('selected') or {}
        obb = selected.get('obb') or {}
        selection = result.get('selection')
        row = {
            'pcd': str(path),
            'result': str(args.output_dir / name),
            'status': result.get('status'),
            'clusters': result.get('cluster_count', 0),
            'selected_center_xyz': obb.get('center_xyz'),
            'long_side_m': obb.get('long_side_m'),
            'short_side_m': obb.get('short_side_m'),
            'height_m': obb.get('height_m'),
            'yaw_camera_xy_deg': obb.get('yaw_camera_xy_deg'),
            'point_count': obb.get('point_count'),
            'quality_flags': selected.get('quality_flags'),
            'selection_mode': (selection or {}).get('mode'),
            'selection_reason': (selection or {}).get('reason'),
            'target_index': (selection or {}).get('selected_index'),
            'seed_inside': (selection or {}).get('seed_inside'),
            'target_distance_px': (selection or {}).get('distance_px'),
            'roi_overlap': (selection or {}).get('roi_overlap'),
        }
        summary['results'].append(row)
        print(json.dumps(row, ensure_ascii=False))
    (args.output_dir / 'summary.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8')
    return 0 if all(r['status'] == 'OK' for r in summary['results']) else 2


if __name__ == '__main__':
    raise SystemExit(main())
