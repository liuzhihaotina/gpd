#!/usr/bin/env python3
"""Audit existing Aurora hand-eye evidence before attempting any solve.

Local JSON only. Tests necessary AX=XB invariants without choosing X, branches
or pose labels to make a calibration look good. Repeated static frames are not
independent robot arrivals. No calibration solver, ROS, SSH or servo interface.
"""
from __future__ import annotations
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from inspect_aurora_marker_excitation_readonly import (
    marker_pose, pose_matrix, rotation_angle, excitation)

HERE=Path(__file__).resolve().parent
DATA=HERE.parent/'data'
BUNDLES=[
    ('home_early','aurora_marker_home_bundle_20261019_060114'),
    ('pose02','aurora_marker_pose02_bundle_20261019_101137'),
    ('pose03','aurora_marker_pose03_bundle_20261019_103026'),
    ('pose02_return','aurora_marker_pose02_repeat_20261019_103918'),
    ('pose03_same_direction','aurora_marker_d_prepare_bundle_20261019_105554'),
    ('pose03_opposite_direction','aurora_marker_i_return_bundle_20261019_112332')]


def quantiles(values):
    v=np.asarray(values,float)
    if v.size==0 or not np.isfinite(v).all():
        raise ValueError('empty/nonfinite statistics')
    return {'min':float(v.min()),'median':float(np.median(v)),
            'max':float(v.max()),'q05':float(np.quantile(v,.05)),
            'q95':float(np.quantile(v,.95))}


def relative_angle_gap(robot_i,robot_j,camera_i,camera_j):
    """Rotation conjugacy requires equal angles, independently of extrinsic X."""
    a=rotation_angle((np.linalg.inv(robot_j)@robot_i)[:3,:3])
    b=rotation_angle((camera_j@np.linalg.inv(camera_i))[:3,:3])
    return a,b,abs(a-b)


def same_endpoint_camera_delta(camera_i,camera_j):
    """Rigid left multiplication cannot erase marker-pose difference at same E."""
    return {'translation_norm_m':float(np.linalg.norm(camera_i[:3,3]-camera_j[:3,3])),
            'rotation_deg':rotation_angle(camera_i[:3,:3].T@camera_j[:3,:3])}


def load_bundle(root,label,directory,provenance):
    folder=root/directory
    report=provenance(folder/'report.json')
    pnp=provenance(folder/'pnp_diagnostic.json')
    corners=provenance(folder/'pnp_input.json')
    if report.get('servo_command_sent') is not False or not report['quality']['accepted']:
        raise ValueError('bundle not accepted read-only capture')
    frames=report['frames'];pulses=frames[0]['fk_input_id6_to_id2']
    if any(f['fk_input_id6_to_id2']!=pulses for f in frames):
        raise ValueError('FK inputs vary during bundle')
    E=pose_matrix(frames[0]['computed_fk_xyz_wxyz'])
    if any(not np.allclose(pose_matrix(f['computed_fk_xyz_wxyz']),E,atol=1e-12) for f in frames):
        raise ValueError('FK differs for same bundle inputs')
    ids={f['index'] for f in frames}
    branches=[[],[]];rms=[[],[]]
    for f in pnp['frames']:
        if f['index'] not in ids:raise ValueError('PnP frame has no corresponding capture')
        hypotheses=[h for h in f['axis_hypotheses']
                    if abs(h['edge_01_m']-.0245)<1e-10 and abs(h['edge_12_m']-.0249)<1e-10]
        if len(hypotheses)!=1 or len(hypotheses[0]['solutions'])!=2:
            raise ValueError('expected fixed 24.5x24.9mm model and two branches')
        for k,s in enumerate(hypotheses[0]['solutions']):
            if s['all_corners_in_front'] is not True:raise ValueError('negative-depth marker')
            branches[k].append(marker_pose(s));rms[k].append(s['rms_px'])
    pixels=np.array([f['corners_px'] for f in corners['frames']])
    if pixels.shape!=(len(frames),4,2):raise ValueError('unexpected corner frame count')
    median=np.median(pixels,axis=0)
    return {'label':label,'directory':directory,'pulses':pulses,'endpoint':E,
            'branches':branches,'rms':rms,'corner_median':median,
            'corner_static_max_deviation_px':float(np.linalg.norm(pixels-median,axis=2).max()),
            'camera_config_sha256':report['camera_config_sha256'],
            'frame_count':len(frames),'independent_arrival_count':1}


def compare(a,b):
    robot_angle=rotation_angle((np.linalg.inv(b['endpoint'])@a['endpoint'])[:3,:3])
    cases=[]
    same=np.allclose(a['endpoint'],b['endpoint'],atol=1e-12)
    for ki,kj in itertools.product(range(2),repeat=2):
        camera_angles=[];gaps=[];translations=[]
        for ci,cj in itertools.product(a['branches'][ki],b['branches'][kj]):
            _,angle,gap=relative_angle_gap(a['endpoint'],b['endpoint'],ci,cj)
            camera_angles.append(angle);gaps.append(gap)
            translations.append(same_endpoint_camera_delta(ci,cj)['translation_norm_m']*1000)
        case={'branch_i':ki,'branch_j':kj,
              'relative_camera_angle_deg':quantiles(camera_angles),
              'robot_camera_angle_gap_deg':quantiles(gaps),
              'meaning':'all temporal cross-pairs; not independent robot repeats'}
        if same:
            case['camera_marker_translation_gap_mm_invariant_to_fixed_handeye']=quantiles(translations)
        cases.append(case)
    shift=np.linalg.norm(b['corner_median']-a['corner_median'],axis=1)
    return {'i':a['label'],'j':b['label'],'same_fk_endpoint':bool(same),
            'robot_relative_angle_deg':robot_angle,'branch_cases':cases,
            'corner_median_shift_norms_px':shift.tolist() if same else None,
            'branch_selection_performed':False}


def audit(root):
    sources=[]
    def load(path):
        content=path.read_bytes();sources.append({'path':str(path),'sha256':hashlib.sha256(content).hexdigest()})
        return json.loads(content)
    bundles=[load_bundle(root,label,d,load) for label,d in BUNDLES]
    public=[{k:v for k,v in b.items() if k not in ('endpoint','branches','rms','corner_median')}|
            {'branch_image_rms_px':[quantiles(v) for v in b['rms']]} for b in bundles]
    pairs=[compare(a,b) for a,b in itertools.combinations(bundles,2)]
    recent=load(root/'aurora_marker_three_pose_quality_01.json')
    static=load(root/'aurora_marker_static_baseline_01/summary.json')
    background=load(root/'aurora_marker_pose02_repeat_20261019_103918/scene_motion_offline/summary.json')
    repeat=load(root/'aurora_marker_static_return_baseline_01/summary.json')
    opposite=load(root/'aurora_marker_i_return_bundle_20261019_112332/summary.json')
    same_direction=load(root/'aurora_marker_d_prepare_bundle_20261019_105554/summary.json')
    unique={tuple(b['pulses']):b['endpoint'] for b in bundles}
    # Repeated static frames and repeated nominal endpoints cannot create new
    # robot motion directions for calibration excitation.
    unique_excitation=excitation(list(unique.values()))
    recent_pairs=[]
    for p in recent['pairwise']:
        branches=[]
        for c in p['branch_cases']:
            branches.append({k:c[k] for k in ('branch_i','branch_j','marker_relative_rotation_deg','robot_marker_angle_gap_deg')})
        recent_pairs.append({'i':p['i'],'j':p['j'],'robot_relative_rotation_deg':p['robot_relative_rotation_deg'],
                             'branch_cases':branches,'source':'recent home preflight plus two full bundles'})
    repeat_evidence={
        'scene_stationary_user_confirmed':repeat['user_scene_stationary_confirmed'],
        'static_window_total_span_s':static['total_actual_span_s'],
        'max_static_corner_shift_between_windows_px':static['last_window_vs_first_corner_max_shift_px'],
        'same_direction_corner_shift_px':same_direction['corner_shift_norms_from_previous515_px'],
        'opposite_direction_corner_shift_px':opposite['corner_shift_norms_px'],
        'opposite_direction_pnp_translation_norm_mm_diagnostic_only':opposite['pnp_difference_norm_m']*1000,
        'opposite_direction_scene_regions':opposite['scene_regions'],
        'pose02_return_background_prediction':background['background_prediction_residual'],
        'independent_pose03_increasing_arrivals':2,'independent_pose03_decreasing_arrivals':1,
        'backlash_cause_uniquely_identified':False,
        'millimeter_backlash_compensation_identified':False}
    return {'schema':'aurora-handeye-dataset-usability-audit-v1','source_files':sources,
        'bundles':public,'capture_bundle_count':len(bundles),
        'static_frame_count':sum(b['frame_count'] for b in bundles),
        'unique_robot_pose_count':len(unique),'unique_pose_excitation':unique_excitation,
        'pairwise_all_frames_all_branches':pairs,
        'recent_three_pose_conjugacy_check':recent_pairs,
        'repeatability_evidence':repeat_evidence,
        'dataset_decision':{'usable_for_diagnostics':True,'ready_for_reliable_handeye_solve':False,
            'heldout_distinct_pose_count':0,'paper_ruler_size_uncertainty_quantified':False,
            'known_fixed_board_continuity_across_all_bundles':False,
            'rejection_reasons':['only_three_unique_nearby_robot_poses',
                'no_independent_distinct_pose_holdout',
                'identical_nominal_endpoint_does_not_reproduce_scene_after_return',
                'observed_relative_rotation_angles_do_not_match_robot_angles_within_fixed_handeye_model',
                'board_metric_size_and_fixed_scene_continuity_not_independently_verified'],
            'reason_not_to_fit':'a solver can absorb contradictory evidence into a candidate, but cannot make identical E map different C to one fixed board',
            'confounding_factors':['PnP model/planar branches','robot repeatability/zeros','mount flex',
                                  'table/board motion or shape','long-term drift']},
        'calibration_solved':False,'calibration_deployed':False,
        'execution_allowed':False,'servo_command_sent':False,
        'next_data_requirements':['test robot/camera return-repeatability before another handeye solve',
            'use fixed reference and record approach direction/settle interval',
            'preplan distinct multi-axis poses plus heldout poses',
            'save raw synchronized evidence at every arrival',
            'do not request block grasp/height measurements as substitute for calibration']}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data-dir',type=Path,default=DATA)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    report=audit(a.data_dir)
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Dataset audit:',a.output)
    print('Bundles / static frames / distinct poses:',report['capture_bundle_count'],report['static_frame_count'],report['unique_robot_pose_count'])
    print('Decision:',json.dumps(report['dataset_decision'],ensure_ascii=False))
    for x in report['pairwise_all_frames_all_branches']:
        if x['same_fk_endpoint']:
            case=x['branch_cases'][0]
            print('same endpoint',x['i'],x['j'],'corner px',np.round(x['corner_median_shift_norms_px'],3),
                'PnP translation gap mm',round(case['camera_marker_translation_gap_mm_invariant_to_fixed_handeye']['median'],3))


if __name__=='__main__':
    main()
