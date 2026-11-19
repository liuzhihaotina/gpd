#!/usr/bin/env python3
"""Offline SDK-equivalent algebra validated against archived computed FK.

No ROS imports, hardware access, offset application, or calibration fitting.
Position replies from separate windows are hypothetical FK inputs, not pose.
"""
import argparse
import ast
import hashlib
import itertools
import json
import math
from pathlib import Path
import numpy as np
import yaml

ROOT=Path('/ws/docs/真机/tmp')
DATA=ROOT/'data'
TRANSFORM=DATA/'aurora_chain_sources_v1/live_transform.py'


def digest(path):
    return {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def constants():
    names={'link1','link2','link3','tool_link',*[f'joint{i}_map' for i in range(1,6)]}
    result={}
    for n in ast.parse(TRANSFORM.read_text()).body:
        if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in names:
            result[n.targets[0].id]=ast.literal_eval(n.value)
    return result


CONST=constants()
# Value in archived source's non-Slide_Rails branch; validated below against FK.
BASE=.094605


def rz(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])


def ry(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,0,s],[0,1.,0],[-s,0,c]])


def rx(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[1.,0,0],[0,c,-s],[0,s,c]])


def angles(pulses):
    p=np.asarray(pulses,float)
    if p.shape!=(5,) or not np.isfinite(p).all() or np.any((p<0)|(p>1000)):
        raise ValueError('expected five finite ID6..2 pulse values in [0,1000]')
    return np.radians([((v-m[2])/(m[1]-m[0]))*(m[4]-m[3])+m[5]
                       for v,m in zip(p,[CONST[f'joint{i}_map'] for i in range(1,6)])])


def fk(pulses):
    a,b,c,d,e=angles(pulses)
    bends=np.array([b,b+c,b+c+d+math.pi/2])
    lengths=np.array([CONST['link1'],CONST['link2'],CONST['link3']+CONST['tool_link']])
    radius=float(np.cos(bends)@lengths)
    T=np.eye(4);T[:3,:3]=rz(a)@ry(bends[-1])@rx(e)
    T[:3,3]=[radius*math.cos(a),radius*math.sin(a),BASE-float(np.sin(bends)@lengths)]
    return T


def archived_matrix(pose):
    v=np.asarray(pose,float)
    if v.shape!=(7,) or not np.isfinite(v).all():raise ValueError('invalid archived pose')
    w,x,y,z=v[3:];q=np.array([w,x,y,z]);q=q/np.linalg.norm(q);w,x,y,z=q
    T=np.eye(4);T[:3,3]=v[:3]
    T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
              [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
              [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return T


def rotation_angle(R):
    # atan2 form stable near zero, unlike trace acos.
    skew=np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])/2
    return math.degrees(math.atan2(np.linalg.norm(skew),np.clip((np.trace(R)-1)/2,-1,1)))


def tilt(normal):
    n=np.asarray(normal,float);n=n/np.linalg.norm(n)
    return math.degrees(math.acos(np.clip(abs(n[2]),0,1)))


def regression():
    rows=[];sources=set()
    def add(path,pulses,pose,label):
        T=fk(pulses);ref=archived_matrix(pose)
        rows.append({'source':str(path),'label':label,'pulses':pulses,
            'xyz_residual_m':float(np.linalg.norm(T[:3,3]-ref[:3,3])),
            'rotation_matrix_max_abs_residual':float(np.max(np.abs(T[:3,:3]-ref[:3,:3]))),
            'rotation_residual_deg':rotation_angle(T[:3,:3]@ref[:3,:3].T)})
        sources.add(path)
    p=DATA/'aurora_home_id6_495_505_fk_path_v1.json'
    for i,r in enumerate(json.loads(p.read_text())['points']):add(p,r['pulse_id6_to_id2'],r['sdk_fk_xyz_wxyz'],str(i))
    p=DATA/'aurora_static_Y140L40_v1/pose.json';r=json.loads(p.read_text())
    add(p,[500,600,825,110,500],r['arm_state']['endpoint_pose_xyz_quaternion_wxyz'],'static_home')
    for p in sorted(DATA.glob('aurora_marker*/report.json')):
        for r in json.loads(p.read_text()).get('frames',[]):
            if 'fk_input_id6_to_id2' in r and 'computed_fk_xyz_wxyz' in r:
                add(p,r['fk_input_id6_to_id2'],r['computed_fk_xyz_wxyz'],str(r['index']))
    p=DATA/'aurora_manual_grasp_lift_10mm_review.json';r=json.loads(p.read_text())
    for k in ('source_fk','candidate_fk'):
        v=r[k];add(p,v['input_pulses_id6_to_id2'],v['pose_xyz_wxyz'],k)
    p=DATA/'aurora_position_generalization_manual_grasp_lift10_review.json';r=json.loads(p.read_text())
    add(p,r['current_id6_to_id1'][:5],r['current_fk_xyz_wxyz'],'current')
    add(p,r['candidate_id6_to_id1'][:5],r['candidate_actual_fk_xyz_wxyz'],'candidate')
    p=DATA/'aurora_next_down10_fourth_result_20261020_105640.json';r=json.loads(p.read_text())
    add(p,r['target_id6_to_id1'][:5],r['result']['actual_fk_xyz_wxyz'],'baseline_grasp')
    valid=all(r['xyz_residual_m']<1e-8 and r['rotation_matrix_max_abs_residual']<1e-7 for r in rows)
    return {'passed':valid,'count':len(rows),'unique_pulse_vectors':len({tuple(r['pulses']) for r in rows}),
            'max_xyz_residual_m':max(r['xyz_residual_m'] for r in rows),
            'max_rotation_matrix_abs_residual':max(r['rotation_matrix_max_abs_residual'] for r in rows),
            'rows':rows,'sources':[digest(p) for p in sorted(sources)]}


def audit():
    reg=regression()
    if not reg['passed']:raise ValueError('SDK archive regression failed; no sensitivity results')
    cam=ROOT.parent/'received/camera_info.yaml'
    if hashlib.sha256(cam.read_bytes()).hexdigest()!='15b374fddb09ce2dedb61a0f5571016db5ea42e2f353a82e87a99483815e5c46':
        raise ValueError('Aurora calibration identity changed')
    H=np.array(yaml.safe_load(cam.read_text())['hand2cam_tf_matrix'],float)
    evidence_path=DATA/'servo_v4_reentry_20261022_041858/six_servo_evidence_table.json'
    evidence=json.loads(evidence_path.read_text());e={r['servo_id']:r for r in evidence['rows']}
    for src in evidence['sources']:
        if digest(Path(src['path']))['sha256']!=src['sha256']:raise ValueError('evidence source changed')
    home=[e[i]['prior_target_cache'] for i in (6,5,4,3,2)]
    E0=fk(home);C0=E0@H
    capture=DATA/'aurora_static_Y140L40_v1/pose.json';p=json.loads(capture.read_text())
    normals=[np.array(s['table_normal'],float) for s in p['samples'] if s.get('frame_accepted') is True]
    camera_point=np.array(p['pose']['center_m'],float)
    # Historical unvalidated TCP template, not current physical fingertip geometry.
    tcp=np.array([-.04073632180,.00908331415,-.03106667297])
    nominal_normal_tilts=[tilt(C0[:3,:3]@n) for n in normals]
    baseline_center=(C0@np.r_[camera_point,1])[:3]
    def compare(pulses,label):
        E=fk(pulses);C=E@H
        end_delta=(E[:3,3]-E0[:3,3])*1000
        cam_delta=(C[:3,3]-C0[:3,3])*1000
        point_delta=((C@np.r_[camera_point,1])[:3]-baseline_center)*1000
        tcp_delta=((E@np.r_[tcp,1])[:3]-(E0@np.r_[tcp,1])[:3])*1000
        plane_tilts=[tilt(C[:3,:3]@n) for n in normals]
        return {'label':label,'hypothetical_pulses_id6_to_id2':list(pulses),
            'sdk_joint_angle_delta_deg':np.degrees(angles(pulses)-angles(home)).tolist(),
            'camera_rotation_change_deg':rotation_angle(C[:3,:3]@C0[:3,:3].T),
            'endpoint_delta_mm':end_delta.tolist(),'endpoint_delta_norm_mm':float(np.linalg.norm(end_delta)),
            'camera_origin_delta_mm':cam_delta.tolist(),'camera_origin_delta_norm_mm':float(np.linalg.norm(cam_delta)),
            'same_historical_camera_point_base_delta_mm':point_delta.tolist(),
            'same_point_delta_norm_mm':float(np.linalg.norm(point_delta)),
            'historical_unvalidated_tcp_delta_mm':tcp_delta.tolist(),
            'hypothetical_historical_normal_tilt_median_deg':float(np.median(plane_tilts)),
            'hypothetical_historical_normal_tilt_minmax_deg':[min(plane_tilts),max(plane_tilts)],
            'not_historical_correction_or_current_pose':True}
    scenarios=[]
    values=[sorted(set(e[i]['position_replies'])) for i in (6,5,4,3,2)]
    for pulses in itertools.product(*values):scenarios.append(compare(pulses,'cross-window replies used only as hypothetical SDK inputs'))
    single=[]
    for servo,vs in zip((6,5,4,3,2),values):
        for v in vs:
            if v==e[servo]['prior_target_cache']:continue
            pulses=list(home);pulses[6-servo]=v
            single.append(compare(pulses,f'ID{servo} alone'))
    # Serial-chain triangle bound valid for assumed reply deltas, regardless of joint axes.
    joint_bound=sum(max(abs(v-e[i]['prior_target_cache']) for v in e[i]['position_replies'])*.24 for i in (6,5,4,3,2))
    return {'schema':'aurora-hardware-reply-fk-sensitivity-v1','regression':reg,
        'sources':[digest(s) for s in (TRANSFORM,cam,capture,evidence_path)],
        'model_scope':'Algebra inferred from archived SDK transform constants and FK; numerical agreement at archived inputs is not proof of compiled implementation internals or physical correctness.',
        'base_height_m':BASE,'target_pulses_id6_to_id2':home,
        'nominal_historical_normal_tilt_median_deg':float(np.median(nominal_normal_tilts)),
        'single_joint_sensitivity':single,'cross_window_hypothetical_scenarios':scenarios,
        'serial_chain_rotation_triangle_bound_deg':joint_bound,
        'historical_normal_tilt_lower_bound_under_assumed_deltas_deg':float(np.median(nominal_normal_tilts))-joint_bound,
        'offsets_applied':False,'same_time_hardware_vector_available':False,
        'hardware_reply_equals_sdk_input_verified':False,'physical_table_horizontal_verified':False,
        'actual_tcp_verified':False,'current_pose_or_corrected_handeye_estimated':False,
        'robot_contacted':False,'calibration_modified':False,'execution_allowed':False,
        'conclusions':['Under the hypothetical raw-reply-as-SDK-input assumption, observed small joint differences cannot erase the historical ~14deg normal residual.',
            'This does not exclude larger joint zero errors, mounting/handeye errors, firmware coordinate mismatch or physical table/base tilt.',
            'Raw internal offsets are not added or subtracted; their firmware meaning remains unproven.',
            'ID1 is absent from five-axis FK, but actual gripper opening can change physical contact geometry.',
            'ID2 is upstream-excluded for camera; all analyzed vectors use reference ID2=500, so endpoint reference chain is unchanged.',
            'Cross-window FK combinations and old normals are sensitivity probes, not contemporaneous corrections or measured mechanical motion.']}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    result=audit();a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Archive regression:',result['regression']['count'],'rows,',result['regression']['unique_pulse_vectors'],'unique vectors, passed')
    print('Nominal tilt:',result['nominal_historical_normal_tilt_median_deg'])
    print('Rotation triangle bound:',result['serial_chain_rotation_triangle_bound_deg'])
    for s in result['cross_window_hypothetical_scenarios']:
        print(s['hypothetical_pulses_id6_to_id2'],'rotation',s['camera_rotation_change_deg'],'tilt',s['hypothetical_historical_normal_tilt_median_deg'],'endpoint_mm',s['endpoint_delta_norm_mm'],'camera_mm',s['camera_origin_delta_norm_mm'],'same_point_mm',s['same_point_delta_norm_mm'])


if __name__=='__main__':main()
