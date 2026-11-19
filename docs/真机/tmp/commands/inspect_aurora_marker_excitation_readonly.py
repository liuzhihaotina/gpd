#!/usr/bin/env python3
"""Offline excitation and fixed-marker diagnostics; never solves/deploys hand-eye.

Uses existing pose bundles and optional recent single-frame home preflight.
All PnP branches retained; minimum image RMS is used only as a baseline.
Cross-pose marker movement/warp, PnP error, FK error and extrinsic error cannot
be distinguished from this diagnostic alone.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
import yaml


def rotation_vector(v):
    v = np.asarray(v, float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError('invalid rotation vector')
    theta = np.linalg.norm(v)
    if theta < 1e-12:
        return np.eye(3)
    x, y, z = v/theta
    S = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3)+np.sin(theta)*S+(1-np.cos(theta))*(S@S)


def pose_matrix(values):
    v = np.asarray(values, float)
    if v.shape != (7,) or not np.isfinite(v).all():
        raise ValueError('invalid xyz+wxyz')
    w, x, y, z = v[3:]
    norm = np.linalg.norm(v[3:])
    if not .99 <= norm <= 1.01:
        raise ValueError('invalid quaternion norm')
    w, x, y, z = np.array([w, x, y, z])/norm
    T = np.eye(4)
    T[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    T[:3, 3] = v[:3]
    return T


def rotation_angle(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))


def marker_pose(solution):
    T = np.eye(4)
    T[:3, :3] = rotation_vector(solution['rvec'])
    T[:3, 3] = solution['tvec_m']
    if not np.isfinite(T).all() or T[2, 3] <= 0:
        raise ValueError('invalid marker pose')
    return T


def median_frame(frames):
    return sorted(frames, key=lambda f: f['index'])[len(frames)//2]


def load_sample(directory, single_home=False):
    directory = Path(directory)
    if single_home:
        report = json.loads((directory/'preflight.json').read_text())
        values = report['nominal_path_fk'][0]['pose_xyz_wxyz']
        pulses = report['nominal_path_fk'][0]['input_pulses_id6_to_id2']
        pnp = json.loads((directory/'current_pnp.json').read_text())
        provenance = 'recent single-frame home preflight; NOT full synchronized bundle'
    else:
        report = json.loads((directory/'report.json').read_text())
        if report['quality']['accepted'] is not True or report.get('servo_command_sent') is not False:
            raise ValueError('source capture rejected or not read-only')
        frames = report['frames']
        pulses = frames[0]['fk_input_id6_to_id2']
        if any(f['fk_input_id6_to_id2'] != pulses for f in frames):
            raise ValueError('capture FK inputs not stable')
        values = frames[0]['computed_fk_xyz_wxyz']
        pnp = json.loads((directory/'pnp_diagnostic.json').read_text())
        provenance = '10-frame stable-feedback bundle; FK is model computation'
    if pnp.get('servo_command_sent') is not False:
        raise ValueError('PnP source not read-only')
    for frame in pnp['frames']:
        h = frame['axis_hypotheses'][0]
        if abs(h['edge_01_m']-.0245) > 1e-10 or abs(h['edge_12_m']-.0249) > 1e-10:
            raise ValueError('dimension mapping differs')
        if len(h['solutions']) != 2 or not all(s['all_corners_in_front'] for s in h['solutions']):
            raise ValueError('expected two forward PnP branches')
    frame = median_frame(pnp['frames'])
    solutions = frame['axis_hypotheses'][0]['solutions']
    return {'directory': str(directory.resolve()), 'provenance': provenance,
            'pulses': pulses, 'endpoint': pose_matrix(values),
            'marker_branches': [marker_pose(s) for s in solutions],
            'branch_rms_px': [s['rms_px'] for s in solutions],
            'frame_count': len(pnp['frames']),
            'camera_config_sha256': report['camera_config_sha256']}


def excitation(endpoints):
    pairs, stack = [], []
    for i, j in itertools.combinations(range(len(endpoints)), 2):
        A = np.linalg.inv(endpoints[j]) @ endpoints[i]
        pairs.append({'i': i, 'j': j, 'rotation_deg': rotation_angle(A[:3, :3]),
                      'translation_norm_m': float(np.linalg.norm(A[:3, 3]))})
        stack.append(A[:3, :3]-np.eye(3))
    if not stack:
        raise ValueError('at least two poses required')
    singular = np.linalg.svd(np.vstack(stack), compute_uv=False)
    rank = int(np.count_nonzero(singular > 1e-8))
    return {'pairs': pairs, 'translation_linear_system_singular_values': singular.tolist(),
            'translation_linear_system_rank': rank,
            'condition_number': float(singular[0]/singular[-1]) if rank == 3 else None,
            'interpretation': 'rank is necessary, not sufficient; small rotations remain noise-sensitive',
            'dataset_ready_for_calibration': False}


def inspect(samples, hand):
    E = [s['endpoint'] for s in samples]
    report = {'excitation': excitation(E), 'pairwise': [], 'branch_combinations_diagnostic': []}
    # Compare SO(3) angle magnitudes: invariant to hand-eye conjugation, but
    # does not identify which of PnP, board movement, FK or imaging is wrong.
    for i, j in itertools.combinations(range(len(samples)), 2):
        robot_angle = rotation_angle((np.linalg.inv(E[j])@E[i])[:3, :3])
        combos = []
        for bi, bj in itertools.product(range(2), repeat=2):
            Ci, Cj = samples[i]['marker_branches'][bi], samples[j]['marker_branches'][bj]
            camera_angle = rotation_angle((Cj@np.linalg.inv(Ci))[:3, :3])
            Fi, Fj = E[i]@hand@Ci, E[j]@hand@Cj
            combos.append({'branch_i': bi, 'branch_j': bj,
                           'marker_relative_rotation_deg': camera_angle,
                           'robot_marker_angle_gap_deg': abs(camera_angle-robot_angle),
                           'fixed_marker_position_difference_m': float(np.linalg.norm(Fj[:3, 3]-Fi[:3, 3])),
                           'fixed_marker_rotation_difference_deg': rotation_angle(Fi[:3, :3].T@Fj[:3, :3])})
        report['pairwise'].append({'i': i, 'j': j, 'robot_relative_rotation_deg': robot_angle,
                                   'branch_cases': combos})
    for branches in itertools.product(range(2), repeat=len(samples)):
        fixed = [e@hand@s['marker_branches'][b] for e, s, b in zip(E, samples, branches)]
        p = np.array([f[:3, 3] for f in fixed])
        max_pair = max(float(np.linalg.norm(p[i]-p[j]))
                       for i, j in itertools.combinations(range(len(p)), 2))
        report['branch_combinations_diagnostic'].append({
            'branches': list(branches), 'fixed_marker_max_pair_position_difference_m': max_pair,
            'summed_image_rms_px': float(sum(s['branch_rms_px'][b] for s, b in zip(samples, branches)))})
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--home-preflight', type=Path, required=True)
    ap.add_argument('--pose02', type=Path, required=True)
    ap.add_argument('--pose03', type=Path, required=True)
    ap.add_argument('--camera-info', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error('refuse overwrite')
    hand = np.asarray(yaml.safe_load(args.camera_info.read_text())['hand2cam_tf_matrix'], float)
    if hand.shape != (4, 4) or not np.isfinite(hand).all():
        ap.error('invalid hand-eye')
    if not np.allclose(hand[:3, :3].T@hand[:3, :3], np.eye(3), atol=1e-5):
        ap.error('hand-eye not rigid')
    samples = [load_sample(args.home_preflight, True), load_sample(args.pose02), load_sample(args.pose03)]
    result = {'schema': 'aurora-marker-three-pose-quality-v1',
              'inputs': [{k: v for k, v in s.items() if k not in ('endpoint', 'marker_branches')}
                         for s in samples], **inspect(samples, hand),
              'calibration_sha256': hashlib.sha256(args.camera_info.read_bytes()).hexdigest(),
              'servo_command_sent': False, 'execution_allowed': False,
              'calibration_solved': False, 'calibration_deployed': False,
              'limitations': ['only three nearby poses; no independent holdout',
                              'one recent home frame, not a synchronized home baseline',
                              'paper flatness, size uncertainty and board continuity unverified',
                              'low RMS cannot validate metric accuracy',
                              'branch consistency is diagnostic; do not tune branches to fit old hand-eye']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
