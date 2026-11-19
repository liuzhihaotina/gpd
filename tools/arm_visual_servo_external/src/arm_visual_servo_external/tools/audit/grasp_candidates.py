#!/usr/bin/env python3
"""Offline OBB -> analytic top-down candidates.

No ROS, robot, serial or motion. The input OBB must already be in the stated
frame; this tool does not transform it. Strict SDK IK is not evaluated.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from arm_visual_servo_external.planning.grasp_candidates import (
    DEFAULT_PITCHES_DEG,
    generate_topdown_candidates,
)


def load_obb(path: Path) -> tuple[dict, dict]:
    data = json.loads(path.read_text(encoding='utf-8'))
    source = {'path': str(path), 'schema': data.get('schema')}
    if isinstance(data.get('selected'), dict):
        selected = data['selected']
        obb = dict(selected.get('obb') or {})
        if 'quality_flags' not in obb:
            obb['quality_flags'] = list(selected.get('quality_flags') or [])
        source['selection'] = 'selected'
    elif isinstance(data.get('obb'), dict):
        obb = dict(data['obb'])
        source['selection'] = 'obb'
    else:
        obb = dict(data)
        source['selection'] = 'root'
    if 'quality_flags' not in obb:
        obb['quality_flags'] = list(data.get('quality_flags') or [])
    return obb, source


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--obb-json', type=Path, required=True)
    ap.add_argument('--table-z-m', type=float, required=True)
    ap.add_argument('--gripper-max-opening-m', type=float, default=0.062)
    ap.add_argument('--margin-m', type=float, default=0.004)
    ap.add_argument('--pregrasp-clearance-m', type=float, default=0.060)
    ap.add_argument('--pregrasp-clearances', type=float, nargs='+',
                    help='generate several pregrasp clearances; overrides the single value')
    ap.add_argument('--pitches', type=float, nargs='+', default=list(DEFAULT_PITCHES_DEG))
    ap.add_argument('--workspace', type=float, nargs=4,
                    metavar=('R_MIN', 'R_MAX', 'Z_MIN', 'Z_MAX'))
    ap.add_argument('--tool-tcp-endpoint', type=float, nargs=3,
                    metavar=('X', 'Y', 'Z'),
                    help='endpoint-frame TCP vector; endpoint = center - Rz(radial)Ry(pitch) @ tool')
    ap.add_argument('--allow-flagged-obb', action='store_true')
    ap.add_argument('--frame', default=None,
                    help='frame label for the input OBB; no transform is performed')
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args(argv)
    if args.workspace is not None:
        r_min, r_max, z_min, z_max = args.workspace
        if r_min < 0 or r_max < r_min or z_max < z_min:
            ap.error('invalid --workspace')
        workspace = {'r_min': r_min, 'r_max': r_max, 'z_min': z_min, 'z_max': z_max}
    else:
        workspace = None
    obb, source = load_obb(args.obb_json)
    frame = args.frame or obb.get('frame')
    if not frame:
        ap.error('--frame is required; this tool does not transform non-base OBBs')
    if frame not in ('base', 'base_link', 'robot_base'):
        ap.error(f'input OBB frame={frame!r} is not base; no transform is performed')
    obb['frame'] = frame
    result = generate_topdown_candidates(
        obb,
        table_z_m=args.table_z_m,
        gripper_max_opening_m=args.gripper_max_opening_m,
        gripper_margin_m=args.margin_m,
        pregrasp_clearance_m=args.pregrasp_clearance_m,
        pregrasp_clearances_m=args.pregrasp_clearances,
        pitches_deg=args.pitches,
        workspace=workspace,
        require_clean_obb=not args.allow_flagged_obb,
        tool_tcp_endpoint_m=args.tool_tcp_endpoint,
    )
    result['input'] = source
    result['frame'] = frame
    result['parameters'] = {
        'table_z_m': args.table_z_m,
        'gripper_max_opening_m': args.gripper_max_opening_m,
        'margin_m': args.margin_m,
        'pregrasp_clearance_m': args.pregrasp_clearance_m,
        'pregrasp_clearances_m': args.pregrasp_clearances,
        'pitches': args.pitches,
        'workspace': workspace,
        'require_clean_obb': not args.allow_flagged_obb,
        'tool_tcp_endpoint': args.tool_tcp_endpoint,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n',
                           encoding='utf-8')
    print(json.dumps({
        'status': result['status'],
        'frame': frame,
        'accepted_count': result['accepted_count'],
        'rejected_count': result['rejected_count'],
        'output': str(args.output),
        'ik_status': result['reachability']['status'],
        'robot_contacted': False,
        'motion_sent': False,
    }, ensure_ascii=False))
    return 0 if result['status'] == 'OK' else 2


if __name__ == '__main__':
    raise SystemExit(main())
