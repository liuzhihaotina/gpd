#!/usr/bin/env python3
"""Reproduce Aurora grasp diagnostics solely from archived JSON; no robot I/O.

Never estimates a deployable OFFSET, hand-eye or TCP from operator sightings.
Square-silhouette PCA axes are diagnosed, never treated as measured cube edges.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
import yaml
from perception_to_base import quaternion_matrix, apply_plane_correction
from red_cube_geometry import diagnostic_axis
from plan_grid_grasp import END_TCP_M, tcp_correction

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / 'data'


def matrix(pose):
    p = np.asarray(pose, float)
    transform = quaternion_matrix(*p[4:], p[3])
    transform[:3, 3] = p[:3]
    return transform


def read_json(root, filename):
    path = root/filename
    return json.loads(path.read_text()), {'path':str(path),
        'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def fk_from_result(report):
    result = report['result']
    if 'actual_fk_xyz_wxyz' in result:
        return result['actual_fk_xyz_wxyz']
    fk = result['fk']
    return fk['position_xyz_m']+fk['orientation_wxyz']


def rank_report(design):
    singular = np.linalg.svd(np.asarray(design), compute_uv=False)
    rank = int(np.linalg.matrix_rank(design, tol=1e-7))
    return {'columns':len(design[0]), 'rows':len(design), 'rank_at_1e7_tolerance':rank,
            'singular_values':singular.tolist(),
            'full_column_rank':rank == len(design[0])}


def audit(root, camera_path, correction_path):
    hand = np.array(yaml.safe_load(camera_path.read_text())['hand2cam_tf_matrix'])
    records, sources = [], []
    samples = [
        'aurora_resume_sample_20261020_100050/pose.json',
        'aurora_repeat_trial_current_20261020_130302_pose.json',
        'aurora_repeat2_sample_20261020_142929.json',
        'aurora_position_generalization_20261020_233728.json',
        'aurora_direction_check_20261021_000238.json',
        'aurora_direction_rotated_20261021_000452.json']
    for filename in samples:
        r, source = read_json(root, filename); sources.append(source)
        M = matrix(r['arm_state']['endpoint_pose_xyz_quaternion_wxyz']) @ hand
        rows = [s for s in r['samples'] if s.get('frame_accepted') is True]
        axis, origin = diagnostic_axis(r['pose'], rows)
        direction = M[:3,:3] @ axis
        yaw = math.degrees(math.atan2(direction[1], direction[0])) % 180
        old_yaw = math.radians(r['pose']['axis_camera_deg_xy_mod_180'])
        old_direction = M[:3,:3] @ np.array([math.cos(old_yaw), math.sin(old_yaw), 0.])
        old_base_yaw = math.degrees(math.atan2(old_direction[1], old_direction[0])) % 180
        normal = np.mean([s['table_normal'] for s in rows], axis=0)
        normal /= np.linalg.norm(normal)
        nb = M[:3,:3] @ normal
        raw_center = (M @ np.r_[r['pose']['center_m'],1])[:3]
        xy, _ = apply_plane_correction(raw_center[:2],correction_path)
        records.append({'source':filename, 'center_corrected_base_xy_m':xy.tolist(),
            'center_raw_base_z_m':float(raw_center[2]),
            'median_image_pca_eigenvalue_ratio':float(np.median([s['direction_ratio'] for s in rows])),
            'legacy_z_dropped_pca_yaw_deg':old_base_yaw,
            'full_3d_pca_yaw_deg':yaw,
            'pca_yaw_change_due_to_conversion_fix_deg':float((yaw-old_base_yaw+90)%180-90),
            'axis_source':origin, 'is_measured_cube_edge':False,
            'table_normal_base':nb.tolist(),
            'table_normal_tilt_from_base_vertical_deg':math.degrees(math.acos(float(np.clip(abs(nb[2]),0,1)))),
            'raw_rgb_cloud_bundle_saved_by_old_sampler':False})

    # Historical grasp endpoints only, not high-to-grasp motion as XY error.
    baseline, src = read_json(root,'aurora_next_down10_fourth_result_20261020_105640.json');sources.append(src)
    manual, src = read_json(root,'aurora_manual_grasp_lift_10mm_review.json');sources.append(src)
    moved, src = read_json(root,'aurora_position_generalization_manual_grasp_lift10_review.json');sources.append(src)
    configs = [
        ('supervised_baseline',fk_from_result(baseline),[422,364,771,301,500],records[0]),
        ('manually_aligned_same_position',manual['source_fk']['pose_xyz_wxyz'],[434,308,671,218,450],records[1]),
        ('manually_aligned_new_position',moved['current_fk_xyz_wxyz'],[576,305,654,189,600],records[3])]
    grasps, design = [], []
    for label, pose, pulses, observation in configs:
        T = matrix(pose); predicted = T[:3,3]+T[:3,:3]@END_TCP_M
        correction,_ = tcp_correction(pulses[4])
        center = np.array(observation['center_corrected_base_xy_m'])
        adjusted_prediction = predicted[:2]-correction
        design.extend(T[:2,:3].tolist())
        grasps.append({'label':label, 'pulses_id6_to_id2':pulses,
            'sdk_endpoint_xyz_m':pose[:3],
            'historical_tcp_predicted_center_base_m':predicted.tolist(),
            'empirical_xy_correction_m':correction.tolist(),
            'predicted_center_minus_empirical_correction_minus_visual_mm':((adjusted_prediction-center)*1000).tolist(),
            'pitch_deg':math.degrees(math.atan2(-T[2,0],math.hypot(T[0,0],T[1,0]))),
            'meaning':'model-vs-vision consistency only, not true center error',
            'contact_center_and_edge_angle_measured':False})

    # Fixed-paper height sightings for same ID2; do not infer paper height from FK.
    heights = [
        ('aurora_rotated_direction_first_down5_result_20261021_001010.json',71.),
        ('aurora_rotated_direction_down10_result_20261021_001344.json',50.),
        ('aurora_rotated_direction_down10_next_result_20261021_001751.json',38.),
        ('aurora_rotated_direction_down5_cautious_result_20261021_002710.json',36.),
        ('aurora_rotated_direction_down5_v2_result_20261021_004128.json',32.)]
    height_rows, z_design, previous = [], [], None
    for filename, height in heights:
        r,src=read_json(root,filename);sources.append(src)
        pose=fk_from_result(r);T=matrix(pose)
        predicted=(T[:3,3]+T[:3,:3]@END_TCP_M)[2]*1000
        z_design.append([*T[2,:3],-1.])
        row={'source':filename,'operator_mean_tip_height_above_paper_mm':height,
             'sdk_z_mm':pose[2]*1000,'historical_tcp_base_z_mm':float(predicted),
             'height_reference':'paper, not block top',
             'tcp_landmark_matches_fingertip':False}
        if previous:
            row['observed_height_delta_mm']=height-previous[0]
            row['historical_tcp_z_delta_mm']=float(predicted-previous[1])
            row['delta_disagreement_mm']=float(height-previous[0]-(predicted-previous[1]))
        previous=(height,predicted);height_rows.append(row)

    # Coupled endpoint+TCP+grid origin model has five unknowns; report design
    # rank only. Full rank would still not validate these approximate labels.
    unknown_origin_design=[]
    for _,pose,_,_ in configs:
        rot=matrix(pose)[:2,:3]
        unknown_origin_design.extend(np.column_stack((rot,-np.eye(2))).tolist())
    return {'schema':'aurora-grasp-offline-audit-v1', 'source_files':sources,
        'calibration':{'camera_info_path':str(camera_path),
            'camera_info_sha256':hashlib.sha256(camera_path.read_bytes()).hexdigest(),
            'correction_path':str(correction_path),
            'correction_sha256':hashlib.sha256(correction_path.read_bytes()).hexdigest()},
        'direction_and_plane':records, 'grasp_model_consistency':grasps,
        'height_observations':height_rows,
        'identifiability':{'tcp_xyz_from_three_pose_xy_equations':rank_report(design),
            'tcp_xyz_plus_unknown_grid_origin_xy':rank_report(unknown_origin_design),
            'fingertip_xyz_plus_unknown_paper_base_z':rank_report(z_design)},
        'conclusions':[
            'Legacy camera-XY PCA angle was lifted with zero Z; use archived full 3D axes instead.',
            'PCA is not a square edge estimator, even after fixing 3D conversion.',
            'Transformed support normal tilts about 14deg from SDK base vertical; this flags chain consistency, not uniquely a bad hand-eye.',
            'Original sampler saved statistics but not the trial RGB/cloud arrays. Top-edge extraction cannot be replayed on these trials.',
            'Manual wrist/pitch changes move physical TCP; fixed-wrist endpoint equality does not imply gripper-center equality.',
            'These reports lack exact contact landmark/angle and independent absolute centers; no deployable TCP/height model is fitted.',
            'Height increments include inconsistent coarse readings; do not calibrate them as exact millimeter labels.',
            'Near-square rectangle extraction is implemented only as a depth-supported candidate; missing footprint evidence must remain explicit.'
        ],
        'calibration_modified':False,'deployment_allowed':False,
        'execution_allowed':False,'servo_command_sent':False,
        'current_scene_policy':'block was moved/reset after power-off; all archived frames remain historical only'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-dir',type=Path,default=DATA)
    parser.add_argument('--camera-info',type=Path,default=HERE.parents[1]/'received/camera_info.yaml')
    parser.add_argument('--correction',type=Path,default=DATA/'perception_plane_correction_v1.json')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():parser.error('refuse overwrite')
    report=audit(args.data_dir,args.camera_info,args.correction)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Offline audit:',args.output)
    for row in report['grasp_model_consistency']:
        print(row['label'],'model-vs-vision XY mm',np.round(row['predicted_center_minus_empirical_correction_minus_visual_mm'],3))
    for name,r in report['identifiability'].items():
        print(name,'rank',r['rank_at_1e7_tolerance'],'/',r['columns'])


if __name__=='__main__':
    main()
