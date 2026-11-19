#!/usr/bin/env python3
"""Offline, typed boundary between display/table coordinates and empirical XY.

Never use inverse display transform as a learned physical gripper correction.
No ROS, IK service, motion script or calibration file changes.
"""
import hashlib
import json
from pathlib import Path
import numpy as np
from audit_historical_manual_grid_capability import load_manual,fit,summary
from plan_grid_grasp import FIXED_POINT_BASE_XY_M,END_TCP_M,solve_nominal_fk_xy,tcp_correction
from audit_aurora_hardware_fk_sensitivity import fk

DATA=Path('/ws/docs/真机/tmp/data')
CAPTURE=DATA/'aurora_cloud_fixed_corner_20261022_105757'


def rigid(rotation,origin):
    R=np.asarray(rotation,float);o=np.asarray(origin,float)
    if (R.shape!=(3,3) or o.shape!=(3,) or not np.isfinite(R).all()
            or not np.isfinite(o).all() or not np.allclose(R@R.T,np.eye(3),atol=1e-8)
            or not np.isclose(np.linalg.det(R),1.,atol=1e-8)):
        raise ValueError('invalid rigid display transform')
    return R,o


def base_to_display(base_m,rotation,origin):
    R,o=rigid(rotation,origin);p=np.asarray(base_m,float)
    if p.shape!=(3,) or not np.isfinite(p).all():raise ValueError('invalid point')
    return (R@(p-o))*1000


def display_to_base(display_mm,rotation,origin):
    R,o=rigid(rotation,origin);p=np.asarray(display_mm,float)
    if p.shape!=(3,) or not np.isfinite(p).all():raise ValueError('invalid point')
    return o+R.T@(p/1000)


def grid_xy_to_empirical_model_target(grid_mm,pitch_deg,*,id2_reference=500):
    """Coordinates use historically measured grid frame, NOT display inverse.

    Only a diagnostic XY target. Height, direction, IK and clearance absent.
    The wrist reference is explicit; it is NOT an automatically aligned wrist.
    """
    xy=np.asarray(grid_mm,float)
    if xy.shape!=(2,) or not np.isfinite(xy).all():raise ValueError('invalid grid XY')
    if not np.isfinite(pitch_deg) or not 45<=pitch_deg<=55.2:raise ValueError('unsupported pitch')
    if id2_reference!=500:raise ValueError('this bridge diagnostic fixes reference ID2=500')
    center=FIXED_POINT_BASE_XY_M+xy/1000
    endpoint,yaw=solve_nominal_fk_xy(center,pitch_deg)
    correction,_=tcp_correction(id2_reference)
    return {'input_frame':'historical_physical_grid_Xforward_Yleft',
        'input_grid_center_mm':xy.tolist(),'pitch_deg':pitch_deg,'id2_reference':id2_reference,
        'model_center_base_xy_m':center.tolist(),
        'nominal_endpoint_base_xy_m':endpoint.tolist(),
        'empirical_endpoint_base_xy_m':(endpoint+correction).tolist(),
        'radial_yaw_deg':yaw,'height_target_m':None,'joint_pulse_targets':None,
        'object_direction_aligned':False,'physical_point_accuracy_verified':False,
        'execution_allowed':False,'input_is_top_center_projected_to_table_assumption':True}


def digest(path):return {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def audit():
    display_path=CAPTURE/'display_leveled_transform.json';a=json.loads(display_path.read_text())
    R,o=rigid(a['rotation_base_components_to_display'],a['origin_base_model_m'])
    top_path=CAPTURE/'red_top_center.json';top=json.loads(top_path.read_text())
    top_base=np.array(top['center_sdk_corner_mm'])/1000+np.array([*FIXED_POINT_BASE_XY_M,0])
    c=base_to_display(top_base,R,o);inverse=display_to_base(c,R,o)
    bridge=grid_xy_to_empirical_model_target(c[:2],55.2)
    nominal=np.array(bridge['model_center_base_xy_m'])
    # Historical grid labels not used to fit or alter this transform.
    # Their center estimator differs from this point cloud's top rectangle.
    # Applying old current-display transform is ONLY a transfer stress test.
    correction_path=DATA/'perception_plane_correction_v1.json'
    correction=json.loads(correction_path.read_text())
    sources=[display_path,top_path,correction_path]
    files={'A':'online_a_base_v1.json','D':'online_d_base_v1.json',
           'E':'online_red_object_base_v1.json','L20':'online_c2_base_v2.json'}
    rows=[]
    for row in correction['training']+correction['validation']:
        path=DATA/files[row['name']];src=json.loads(path.read_text());sources.append(path)
        raw=np.array(src.get('center_base_raw_m',src['center_base_m']))
        pred=base_to_display(raw,R,o)
        truth=(np.array(row['truth_base_xy_m'])-FIXED_POINT_BASE_XY_M)*1000
        delta=pred[:2]-truth
        rows.append({'label':row['name'],'historical_label_grid_xy_mm':truth.tolist(),
            'old_center_transformed_by_current_display_mm':pred.tolist(),
            'difference_xy_mm':delta.tolist(),'difference_norm_mm':float(np.linalg.norm(delta)),
            'not_equivalent_estimator_or_same_session':True,
            'not_valid_independent_accuracy_test_for_current_transform':True,
            'shows_transfer_not_automatically_justified':True})
    manual=load_manual();primary=[r for r in manual if r['id']!=5]
    x,fit_info=fit(primary)
    np.testing.assert_allclose(x[:3],END_TCP_M,atol=1e-10)
    np.testing.assert_allclose(x[3:],FIXED_POINT_BASE_XY_M,atol=1e-10)
    # Physically measured historical pointing pose, independent of original fit.
    pulses=[450,239,566,168,502];pose=fk(pulses)
    predicted=(pose[:3,3]+pose[:3,:3]@x[:3])[:2]-x[3:]
    physical=np.array([162.,-71.5]);intended=np.array([160.,-70.])
    return {'schema':'table-display-empirical-grid-bridge-audit-v1',
        'current_display_anchor':{'top_center_display_mm':c.tolist(),
            'anchor_used_to_define_transform':True,'independent_validation':False},
        'inverse_cancellation_check':{'raw_model_top_center_base_m':top_base.tolist(),
            'inverse_display_top_center_base_m':inverse.tolist(),
            'difference_norm_m':float(np.linalg.norm(inverse-top_base)),
            'meaning':'inverting display transformation recovers old model point exactly; no physical error correction'},
        'separate_grid_interface':bridge,
        'not_interchangeable_base_xy_difference_mm':((inverse[:2]-nominal)*1000).tolist(),
        'historical_current_display_transfer_diagnostic':rows,
        'estimator_transfer_decision':'not established; do not refit using failed labels or call these true current-transform holdouts',
        'historical_mechanical_model_reproduction':fit_info,
        'historical_independent_pointing':{'cached_pulse_ids6_to2':pulses,
            'measured_midpoint_grid_xy_mm':physical.tolist(),'intended_grid_xy_mm':intended.tolist(),
            'measured_minus_intended_mm':(physical-intended).tolist(),
            'measured_minus_intended_norm_mm':float(np.linalg.norm(physical-intended)),
            'predicted_grid_xy_mm_from_fixed_tcp_model':(predicted*1000).tolist(),
            'model_minus_measured_norm_mm':float(np.linalg.norm(predicted*1000-physical)),
            'scope':'single historical pointing, not current repeatability or new camera calibration'},
        'mechanical_subset_leave_one':summary(primary),
        'source_definitions':{'camera': 'original handeye + cached home FK, no added offsets',
            'display': 'table-leveled axes + user140/40 XY anchor, no physical frame survey',
            'physical_grid':'historical manual fixed-corner measurements and empirical TCP fit',
            'SDK_target':'endpoint input to original IK, not camera display point'},
        'gates':{'coordinate_math_roundtrip_passed':True,
            'historical_grid_model_reproduced':True,'new_anchor_xy_matches_assignment':True,
            'display_axes_match_physical_grid_verified':False,
            'new_top_estimator_cross_position_accuracy_verified':False,
            'physical_Z_model_validated_here':False,'wrist_alignment_validated_here':False,
            'current_physical_state_or_clearance_verified':False,'execution_allowed':False},
        'production_calibration_modified':False,'robot_contacted':False,
        'new_hardware_queries':0,'servo_command_sent':False,
        'sources':[digest(p) for p in sources]}


def main():
    result=audit();out=CAPTURE/'table_grid_bridge_audit.json'
    if out.exists():raise ValueError('refuse overwrite')
    out.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Roundtrip error m',result['inverse_cancellation_check']['difference_norm_m'])
    print('Grid target',result['separate_grid_interface'])
    print('Inverse vs empirical center difference mm',result['not_interchangeable_base_xy_difference_mm'])
    print('Historical point',result['historical_independent_pointing'])
    for r in result['historical_current_display_transfer_diagnostic']:
        print('non-equivalent estimator transfer diagnostic',r['label'],r['difference_norm_mm'])


if __name__=='__main__':main()
