#!/usr/bin/env python3
"""Analyze existing low-precision T1 readings without fitting a deployable TCP.

No ROS, SSH or motion. Keep different landmarks separate. Report rank/nullspace
and conditional minimum-norm solutions only as non-identifiability diagnostics.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from fit_d435i_grid_dataset_v2 import quat_R

ROOT = Path('/ws/docs/真机/tmp/data')
T1 = ROOT / 'd435i_tcp_recheck_T1_20261018_101553'


def observability(rotation):
    # Pxy + Rxy T = F + measured_grid_xy.
    matrix = np.c_[rotation[:2, :], -np.eye(2)]
    _, singular, vh = np.linalg.svd(matrix, full_matrices=True)
    rank = int(np.linalg.matrix_rank(matrix))
    return matrix, rank, singular, vh[rank:].T


def analyze_landmark(name, left, right, position, rotation, old_tcp, corner):
    left, right = np.asarray(left, float), np.asarray(right, float)
    if left.shape != (2,) or right.shape != (2,) or not np.isfinite([left, right]).all():
        raise ValueError('invalid landmark readings')
    midpoint = (left+right)/2
    predicted = (position + rotation @ old_tcp)[:2] - corner
    residual = midpoint/1000 - predicted
    # FIXED-CORNER assumption, and identical landmark assumption. Neither has
    # been independently established. This is not a calibration result.
    rxy = rotation[:2]
    conditional_delta = np.linalg.pinv(rxy) @ residual
    _, _, vh = np.linalg.svd(rxy, full_matrices=True)
    null = vh[-1]
    return {
        'landmark': name,
        'left_grid_xy_mm': left.tolist(), 'right_grid_xy_mm': right.tolist(),
        'midpoint_grid_xy_mm': midpoint.tolist(),
        'xy_spacing_mm': float(np.linalg.norm(right-left)),
        'old_model_midpoint_grid_xy_mm': (predicted*1000).tolist(),
        'measured_minus_old_model_xy_mm': (residual*1000).tolist(),
        'residual_norm_mm': float(np.linalg.norm(residual)*1000),
        'conditional_diagnostic_NOT_parameter_update': {
            'assumptions': ['historical corner base XY exactly correct',
                            'measured landmark midpoint equals historical TCP point',
                            'manual projection has zero error'],
            'minimum_norm_delta_tcp_end_mm': (conditional_delta*1000).tolist(),
            'unobservable_tcp_direction_end_unit': null.tolist(),
            'solution_family': 'old_tcp + delta + lambda_m * null; all reproduce same T1 XY',
            'xy_effect_of_10mm_null_change_at_T1_mm': (rxy @ (null*.010)*1000).tolist(),
        },
        'fit_eligible': False,
        'projection_uncertainty_mm': None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=ROOT/'d435i_existing_data_diagnostic_v1.json')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('refuse overwrite; specify new report path')
    source = T1/'sample.json'
    alternate = T1/'front_edge_measurement.json'
    grid_path = ROOT/'d435i_grid_correction_fit_v2_after_forward115.json'
    sample, front, grid = [json.loads(p.read_text()) for p in (source, alternate, grid_path)]
    position = np.array(sample['fk_position_xyz_m'])
    rotation = quat_R(sample['fk_quaternion_wxyz'])
    tcp = np.array(sample['historical_tcp_end_frame_m'])
    corner = np.array(sample['historical_corner_base_xy_m_prior'])
    landmarks = [
        analyze_landmark('inner_contact_centers_rough_projection',
                         sample['measured_left_grid_xy_mm'], sample['measured_right_grid_xy_mm'],
                         position, rotation, tcp, corner),
        analyze_landmark('front_edge_midpoints_square_ruler_projection',
                         front['measurements_grid_xy_mm']['left_fingertip_front_edge_midpoint'],
                         front['measurements_grid_xy_mm']['right_fingertip_front_edge_midpoint'],
                         position, rotation, tcp, corner),
    ]
    matrix, rank, singular, nullspace = observability(rotation)
    # Differences across landmarks cannot be used as repeatability statistics.
    midpoint_difference = np.array(landmarks[1]['midpoint_grid_xy_mm']) - landmarks[0]['midpoint_grid_xy_mm']
    height = sample['measured_tip_heights_mm']
    report = {
        'schema': 'd435i-existing-data-diagnostic-v1',
        'sources': [{'path': str(p), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}
                    for p in (source, alternate, grid_path)],
        'scope': 'one unchanged T1 pose, two different landmark definitions; no new physical data',
        'actual_pose_id6_to_id1_recorded': sample['actual_servo_id6_to_id1'],
        'coordinate_convention': 'relative fixed plate corner, forward +X, left +Y',
        'measurements': landmarks,
        'between_landmarks_midpoint_difference_mm': midpoint_difference.tolist(),
        'between_landmarks_is_repeatability_test': False,
        'original_inner_contact_heights_mm': height,
        'original_height_mean_mm': float(np.mean(height)),
        'original_height_difference_mm': float(abs(height[0]-height[1])),
        'heights_reused_for_front_edge_landmarks': False,
        'single_pose_xy_observability': {
            'unknowns': ['tcp_x','tcp_y','tcp_z','corner_x','corner_y'],
            'equations': 2, 'rank': rank, 'nullity': 5-rank,
            'design_matrix': matrix.tolist(), 'singular_values': singular.tolist(),
            'nullspace_basis_columns': nullspace.tolist(),
            'fixed_corner_assumption_tcp_rank': int(np.linalg.matrix_rank(rotation[:2])),
            'fixed_corner_assumption_tcp_nullity': 3-int(np.linalg.matrix_rank(rotation[:2])),
            'height_not_used_as_base_Z': 'paper Z in base and identical landmark binding not measured',
        },
        'camera_grid_assessment': {
            'training_ids': [p['point_id'] for p in grid['training_points']],
            'reassessed_holdout_ids': [p['point_id'] for p in grid['holdout_points']],
            'selected_using_training_only': grid['selected_model_training_only'],
            'position_test_passed': grid['position_test_passed'],
            'model_stats': [{'type': m['type'], 'training': m['training_stats'],
                             'loo': m['training_loo_stats'], 'holdout': m['holdout_stats']}
                            for m in grid['models']],
            'validation_interpretation': grid['validation_interpretation'],
            'origin_coupling': 'camera grid truth and TCP comparison share same historical fixed-corner prior',
        },
        'conclusions': [
            'readings are compatible with model/physical landmark mismatch, not proof of a unique TCP error',
            'do not average two landmark definitions or use their difference as a confidence bound',
            '61.2mm front-edge spacing is plausible but not proof of accurate vertical projection',
            'do not apply residual as universal base XY OFFSET or new TCP',
            'continue offline or staged operator-reviewed diagnostics without requiring more ruler readings',
        ],
        'additional_manual_projection_requested': False,
        'precision_fit_eligible': False, 'deployment_allowed': False,
        'execution_allowed': False, 'servo_command_sent': False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print('REPORT', args.output)
    print('one-pose XY rank', rank, 'unknowns', 5, 'nullity', 5-rank)
    for item in landmarks:
        print(item['landmark'], 'midpoint_mm', item['midpoint_grid_xy_mm'],
              'residual_mm', item['measured_minus_old_model_xy_mm'])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
