#!/usr/bin/env python3
"""Offline D435i grid fit; no ROS, SSH, motion, or deployment writes.

Center estimator: centroid of complete RGB silhouette intersected with the
measured top plane parallel to support, then shifted down by half measured
height. This can retain side-face/silhouette bias; report it explicitly.
Only first saved synchronized frame is available per capture. Ten audit rows
are not ten independently reconstructed geometric centers.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from d435i_reference_camera_chain import camera_transform

ROOT = Path('/ws/docs/真机/tmp/data')
MANIFEST = ROOT / 'd435i_grid_calibration_dataset_v2.json'
HAND = ROOT / 'd435i_handeye_local_20261017_142445/solve_combined_12/d435i_camera_info_candidate_v2.yaml'
FIXED = np.array([0.04542548833, 0.03617133410])
ENDPOINT = np.array([0.10642634494755807, 0., 0.11617187215304375])
Q = np.array([.8763066800438637, 0., .4817536741017153, 0.])
OBSERVATION = [500, 620, 785, 50, 500, 300]


def quat_R(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def fit_plane(depth, K):
    yy, xx = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth > 0)
    roi = valid & (xx >= 100) & (xx <= 350) & (yy >= 300) & (yy <= 430)
    z = depth[roi]
    points = np.c_[(xx[roi]-K[0, 2])*z/K[0, 0],
                   (yy[roi]-K[1, 2])*z/K[1, 1], z]
    if len(points) < 100:
        raise ValueError('insufficient support depth')
    rng = np.random.default_rng(17)
    sample = points[rng.choice(len(points), min(len(points), 30000), replace=False)]
    best, best_count = None, -1
    for _ in range(400):
        q = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(q[1]-q[0], q[2]-q[0])
        length = np.linalg.norm(n)
        if length < 1e-9:
            continue
        n /= length
        d = -float(n @ q[0])
        count = int((np.abs(sample @ n+d) < .004).sum())
        if count > best_count:
            best, best_count = (n, d), count
    if best is None:
        raise ValueError('support RANSAC failed')
    n, d = best
    inside = np.abs(points @ n+d) < .004
    center = points[inside].mean(0)
    _, _, vh = np.linalg.svd(points[inside]-center, full_matrices=False)
    n = vh[-1] / np.linalg.norm(vh[-1])
    d = -float(n @ center)
    return n, d, float(np.sqrt(np.mean((points[inside] @ n+d)**2))*1000)


def center_from_silhouette(mask, depth, K, n, d):
    yy, xx = np.indices(depth.shape)
    red = mask & np.isfinite(depth) & (depth > 0)
    if red.sum() < 100:
        raise ValueError('insufficient valid target depth')
    z = depth[red]
    points = np.c_[(xx[red]-K[0, 2])*z/K[0, 0],
                   (yy[red]-K[1, 2])*z/K[1, 1], z]
    n = np.array(n, float, copy=True)
    separation = points @ n+d
    if np.median(separation) < 0:
        n, d, separation = -n, -d, -separation
    top = separation[(separation > .018) & (separation < .042)]
    if len(top) < 100:
        raise ValueError('insufficient top-band points')
    height = float(np.median(top))
    # All RGB pixels, not depth-valid subset: missing depth must not shift ray.
    pixel = np.array([xx[mask].mean(), yy[mask].mean()])
    ray = np.array([(pixel[0]-K[0, 2])/K[0, 0],
                    (pixel[1]-K[1, 2])/K[1, 1], 1.])
    denominator = float(n @ ray)
    if abs(denominator) < 1e-9:
        raise ValueError('target ray parallel to support plane')
    distance = -(d-height)/denominator
    if distance <= 0:
        raise ValueError('top-plane intersection behind camera')
    top_center = ray * distance
    center = top_center - n * height / 2
    return center, height, len(top), pixel


def reconstruct(item, transform):
    rec = json.loads(Path(item['point_record']).read_text())
    report = json.loads(Path(rec['source_report']).read_text())
    if rec.get('accepted') is not True or rec.get('fit_exclusion_reason'):
        raise ValueError(f'{rec["point_id"]}: rejected record')
    if rec['observation_id6_to_id1'] != OBSERVATION:
        raise ValueError('observation binding differs')
    if [rec['grid_forward_mm'], rec['grid_left_mm']] != [item['grid_forward_mm'], item['grid_left_mm']]:
        raise ValueError('manifest and confirmed grid coordinates differ')
    if report['camera_info']['rgb_info']['frame_id'] != 'camera_color_optical_frame':
        raise ValueError('unexpected camera frame')
    with np.load(rec['source_npz']) as data:
        depth, mask = data['depth_m'], data['red_mask']
    y, x = np.where(mask)
    if not len(x) or x.min() == 0 or y.min() == 0 or x.max() == mask.shape[1]-1 or y.max() == mask.shape[0]-1:
        raise ValueError('target clipped')
    K = np.array(report['camera_info']['rgb_info']['K'], float).reshape(3, 3)
    n, d, rms = fit_plane(depth, K)
    if rms > 1:
        raise ValueError('support RMS exceeds 1mm')
    camera, height, count, pixel = center_from_silhouette(mask, depth, K, n, d)
    base = (transform @ np.r_[camera, 1])[:3]
    grid = np.array([rec['grid_forward_mm'], rec['grid_left_mm']])/1000
    return {'point_id': rec['point_id'], 'point_record': item['point_record'],
            'grid_local_xy_m': grid.tolist(), 'nominal_base_xy_m': (FIXED+grid).tolist(),
            'raw_base_xyz_m': base.tolist(), 'camera_center_m': camera.tolist(),
            'support_rms_mm': rms, 'top_band_points': count,
            'measured_height_mm': height*1000, 'centroid_px': pixel.tolist(),
            'estimator': 'RGB silhouette centroid/top-plane intersection'}


def fit_model(src, dst, kind):
    """Column convention: predicted = A @ source + translation."""
    a, b = np.asarray(src, float), np.asarray(dst, float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 2 or not np.isfinite([a, b]).all():
        raise ValueError('invalid coordinates')
    if np.linalg.matrix_rank(a-a.mean(0)) < 2:
        raise ValueError('degenerate point layout')
    if kind == 'translation':
        A = np.eye(2)
    elif kind == 'similarity':
        ac, bc = a-a.mean(0), b-b.mean(0)
        U, singular, Vt = np.linalg.svd(ac.T @ bc)
        D = np.diag([1., np.linalg.det(Vt.T @ U.T)])
        rotation = Vt.T @ D @ U.T
        scale = float(np.sum(singular * np.diag(D))/np.sum(ac*ac))
        A = scale * rotation
    elif kind == 'affine':
        design = np.c_[a, np.ones(len(a))]
        coefficients = np.linalg.lstsq(design, b, rcond=None)[0]
        A = coefficients[:2].T
    else:
        raise ValueError('unknown model')
    t = b.mean(0) - A @ a.mean(0)
    return A, t


def evaluate(rows, A, t):
    output = []
    for row in rows:
        raw = np.array(row['raw_base_xyz_m'][:2])
        truth = np.array(row['nominal_base_xy_m'])
        prediction = A @ raw+t
        error = (prediction-truth)*1000
        output.append({'point_id': row['point_id'], 'truth_mm': (truth*1000).tolist(),
                       'raw_mm': (raw*1000).tolist(), 'corrected_mm': (prediction*1000).tolist(),
                       'error_mm': error.tolist(), 'error_norm_mm': float(np.linalg.norm(error))})
    return output


def stats(rows):
    errors = np.array([r['error_mm'] for r in rows])
    norms = np.linalg.norm(errors, axis=1)
    return {'rms_mm': float(np.sqrt(np.mean(norms**2))), 'max_mm': float(norms.max()),
            'mean_bias_xy_mm': errors.mean(0).tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'d435i_grid_correction_fit_v2.json')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('refuse overwrite; specify new output path')
    manifest = json.loads(MANIFEST.read_text())
    training_ids = [i['point_id'] for i in manifest['training']]
    holdout_ids = [i['point_id'] for i in manifest['holdout_validation']]
    if (len(training_ids) != 6 or len(holdout_ids) != 3
            or len(set(training_ids+holdout_ids)) != 9):
        raise ValueError('invalid train/holdout split')
    # All grid observations were captured at ID2=500. Bind them explicitly to
    # the virtual reference endpoint; never substitute actual rolled tool FK.
    reference_fk = {'input_pulses_id6_to_id2': OBSERVATION[:5],
                    'solution': True,
                    'pose_xyz_wxyz': [*ENDPOINT.tolist(), *Q.tolist()]}
    H = np.asarray(yaml.safe_load(HAND.read_text())['hand2cam_tf_matrix'])
    T_base_camera = camera_transform(OBSERVATION[:5], reference_fk, H)
    # Fit/select using training only. Holdout reconstructed/evaluated afterwards.
    train = [reconstruct(item, T_base_camera) for item in manifest['training']]
    src = np.array([r['raw_base_xyz_m'][:2] for r in train])
    dst = np.array([r['nominal_base_xy_m'] for r in train])
    models = []
    for kind in ('translation', 'similarity', 'affine'):
        A, t = fit_model(src, dst, kind)
        loo = []
        for index in range(len(train)):
            keep = np.arange(len(train)) != index
            Ai, ti = fit_model(src[keep], dst[keep], kind)
            loo.extend(evaluate([train[index]], Ai, ti))
        models.append({'type': kind, 'matrix': A.tolist(), 'translation_m': t.tolist(),
                       'training': evaluate(train, A, t), 'training_stats': stats(evaluate(train, A, t)),
                       'training_leave_one_out': loo, 'training_loo_stats': stats(loo)})
    # Simplest training-LOO model meeting 5mm max, otherwise best LOO diagnostic.
    qualified = [m for m in models if m['training_loo_stats']['max_mm'] <= 5]
    selected = qualified[0] if qualified else min(models, key=lambda m: m['training_loo_stats']['rms_mm'])
    selected_kind = selected['type']
    hold = [reconstruct(item, T_base_camera) for item in manifest['holdout_validation']]
    # Other holdout model results are diagnostics only, not model selection.
    for model in models:
        model['holdout'] = evaluate(hold, np.array(model['matrix']), np.array(model['translation_m']))
        model['holdout_stats'] = stats(model['holdout'])
    passed = (bool(qualified) and selected['holdout_stats']['max_mm'] <= 5
              and max(abs(x) for x in selected['holdout_stats']['mean_bias_xy_mm']) <= 3)
    report = {'schema': 'd435i-grid-correction-fit-v2', 'manifest': str(MANIFEST),
              'handeye_candidate': str(HAND), 'observation_id6_to_id1': OBSERVATION,
              'observation_endpoint_xyz_wxyz': [*ENDPOINT, *Q],
              'camera_chain': 'FK virtual endpoint at captured upstream joints and reference ID2=500 @ candidate extrinsic',
              'camera_chain_reference_fk': reference_fk,
              'historical_grid_origin_prior_base_xy_m': FIXED.tolist(),
              'training_points': train, 'holdout_points': hold, 'models': models,
              'selected_model_training_only': selected_kind,
              'selection_rule': 'simplest training LOO max<=5mm; otherwise minimum training LOO RMS diagnostic',
              'holdout_coordinate_revision': manifest.get('holdout_coordinate_revision'),
              'validation_interpretation': (
                  'reassessment_after_user_label_correction; not fresh independent validation'
                  if manifest.get('holdout_coordinate_revision', {}).get('post_evaluation_correction')
                  else 'preassigned holdout evaluation'),
              'position_test_passed': passed, 'deployment_allowed': False,
              'execution_allowed': False, 'servo_command_sent': False,
              'limitations': manifest['limitations'] + [
                  'nominal base ground truth depends on historical grid-corner/FK/TCP prior',
                  'silhouette centroid includes side faces; not independently proven geometric center',
                  'correction applies only at bound observation pose; does not validate TCP or height',
                  'holdout metrics must not be used to retune model on same validation set']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print('output', args.output, 'selected', selected_kind, 'position_test_passed', passed)
    for m in models:
        print(m['type'], 'train', m['training_stats'], 'LOO', m['training_loo_stats'], 'holdout', m['holdout_stats'])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
