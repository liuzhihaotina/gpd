#!/usr/bin/env python3
"""Synthetic, local calibration design; never an executable motion plan.

Assess joint-zero/hand-eye/board-pose gauge freedoms before new acquisition.
No observations are fitted, no robot interface or IK invoked. Pose envelopes
are unvalidated hypotheses, not declarations of collision/visibility safety.
"""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import numpy as np
import yaml
from audit_aurora_hardware_fk_sensitivity import (
    DATA,ROOT,CONST,BASE,angles,fk,rz,ry,rx,rotation_angle,regression,digest)

SCALE_M=.1


def fk_angles(q):
    a,b,c,d,e=q
    bends=np.array([b,b+c,b+c+d+math.pi/2])
    lengths=np.array([CONST['link1'],CONST['link2'],CONST['link3']+CONST['tool_link']])
    radius=float(np.cos(bends)@lengths)
    T=np.eye(4);T[:3,:3]=rz(a)@ry(bends[-1])@rx(e)
    T[:3,3]=[radius*math.cos(a),radius*math.sin(a),BASE-float(np.sin(bends)@lengths)]
    return T


def skew(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])


def rot_exp(v):
    v=np.asarray(v,float);theta=float(np.linalg.norm(v));K=skew(v)
    if theta<1e-8:return np.eye(3)+K+.5*K@K
    return np.eye(3)+(math.sin(theta)/theta)*K+((1-math.cos(theta))/theta**2)*K@K


def rot_log(R):
    v=np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])/2
    sine=float(np.linalg.norm(v));cosine=float(np.clip((np.trace(R)-1)/2,-1,1))
    theta=math.atan2(sine,cosine)
    if theta<1e-8:return v
    if sine<1e-8:raise ValueError('near-pi residual outside local design scope')
    return v*(theta/sine)


def perturb(v):
    T=np.eye(4);T[:3,:3]=rot_exp(v[:3]);T[:3,3]=v[3:]*SCALE_M
    return T


def residual(T):
    return np.r_[rot_log(T[:3,:3]),T[:3,3]/SCALE_M]


def numerical_jacobian(function,dimension):
    step=1e-6;J=np.empty((len(function(np.zeros(dimension))),dimension))
    for k in range(dimension):
        d=np.zeros(dimension);d[k]=step
        J[:,k]=(function(d)-function(-d))/(2*step)
    return J


def observability(pulses,X,Y,*,zero_indices=()):
    # Generate ideal synthetic camera board poses from the nominal chain.
    E=[fk(p) for p in pulses];C=[np.linalg.inv(e@X)@Y for e in E]
    dim=12+len(zero_indices)
    def errors(v):
        x=X@perturb(v[:6]);y=Y@perturb(v[6:12]);out=[]
        for pulse,c in zip(pulses,C):
            q=angles(pulse).copy()
            for i,delta in zip(zero_indices,v[12:]):q[i]+=delta
            T=np.linalg.inv(y)@fk_angles(q)@x@c
            out.extend(residual(T))
        return np.array(out)
    J=numerical_jacobian(errors,dim)
    _,s,V=np.linalg.svd(J,full_matrices=False)
    rank=int(np.count_nonzero(s>max(1e-7,s[0]*1e-7)))
    return {'residual_rows':J.shape[0],'unknown_columns':dim,'rank_relative_1e7':rank,
        'singular_values':s.tolist(),'full_column_rank':rank==dim,
        'nullity':dim-rank,'condition_number_if_full_rank':float(s[0]/s[-1]) if rank==dim else None,
        'translation_column_scale_m':SCALE_M,
        'zero_joint_indices_1based':[i+1 for i in zero_indices],
        'nullspace_vectors':V[rank:].tolist()}


def rotation_excitation(pulses):
    blocks=[];degrees=[]
    E=[fk(p) for p in pulses]
    for a,b in itertools.combinations(E,2):
        R=a[:3,:3].T@b[:3,:3];blocks.append(R-np.eye(3));degrees.append(rotation_angle(R))
    s=np.linalg.svd(np.vstack(blocks),compute_uv=False)
    return {'pair_count':len(degrees),'relative_angle_minmax_deg':[min(degrees),max(degrees)],
            'translation_system_singular_values':s.tolist(),
            'all_pairs_are_correlated':True,'static_frames_add_no_unique_poses':True}


def design_pulses(yaw_steps,pitch_steps,elbow_steps=(0,),terminal_steps=(0,)):
    home=[500,600,825,110,500]
    return [[home[0]+a,home[1]+b,home[2]+c,home[3]+d,home[4]]
            for a,b,c,d in itertools.product(yaw_steps,pitch_steps,elbow_steps,terminal_steps)]


def design():
    reg=regression()
    if not reg['passed']:raise RuntimeError('FK archive regression failed')
    cam=ROOT.parent/'received/camera_info.yaml'
    X=np.array(yaml.safe_load(cam.read_text())['hand2cam_tf_matrix'])
    capture=DATA/'aurora_static_Y140L40_v1/pose.json';p=json.loads(capture.read_text())
    home=[500,600,825,110,500];C0=fk(home)@X
    center=np.array(p['pose']['center_m'])
    # Board pose is synthetic. Position uses archived observed point only as a
    # convenience; axes chosen identity; no physical board pose assumed known.
    Y=np.eye(4);Y[:3,3]=(C0@np.r_[center,1])[:3]
    sets={
        'single_pitch_axis_9':design_pulses([0],list(range(-40,41,10))),
        'old_three_nominal':[[500,600,825,110,500],[500,620,825,110,500],[515,620,825,110,500]],
        'two_axis_small_9':design_pulses([-15,0,15],[-20,0,20]),
        'two_axis_moderate_9':design_pulses([-40,0,40],[-40,0,40]),
        'three_upstream_joints_27':design_pulses([-40,0,40],[-40,0,40],[-25,0,25]),
        'four_upstream_joints_81':design_pulses([-40,0,40],[-40,0,40],[-25,0,25],[-20,0,20]),
        'four_upstream_fractional_12':[[500+a,600+b,825+c,110+d,500] for a,b,c,d in
            [(-40,-40,-25,-20),(-40,40,25,20),(40,-40,25,-20),(40,40,-25,20),
             (-40,0,25,-20),(40,0,-25,20),(0,-40,25,20),(0,40,-25,-20),
             (-20,-20,0,20),(20,20,0,-20),(0,0,-25,20),(0,0,25,-20)]],
    }
    summaries=[]
    for label,poses in sets.items():
        summaries.append({'label':label,'unique_pose_count':len({tuple(p) for p in poses}),
            'hypothetical_pulses_id6_to_id2':poses,'execution_allowed':False,
            'rotation_excitation':rotation_excitation(poses),
            'handeye_and_unknown_fixed_board':observability(poses,X,Y),
            'plus_zero_q1_q2_q3_q4':observability(poses,X,Y,zero_indices=(0,1,2,3)),
            'plus_zero_q2_q3_only':observability(poses,X,Y,zero_indices=(1,2))})
    # Constructive exact gauges: base yaw absorbed by board pose, terminal
    # pitch absorbed by constant right hand-eye change when wrist ID2 fixed500.
    rich=sets['three_upstream_joints_27'];delta=math.radians(7.)
    G=np.eye(4);G[:3,:3]=rz(delta)
    q1_error=[];q4_error=[]
    E0=fk_angles(angles(home));q=angles(home).copy();q[3]+=delta
    K=np.linalg.inv(E0)@fk_angles(q)
    for pulse in rich:
        E=fk(pulse);q=angles(pulse).copy();q[0]+=delta
        q1_error.append(float(np.max(np.abs(fk_angles(q)@X@np.linalg.inv(E@X)@Y-G@Y))))
        q=angles(pulse).copy();q[3]+=delta
        q4_error.append(float(np.max(np.abs(fk_angles(q)@np.linalg.inv(K)@X-E@X))))
    # Relative blind poses are distinct parameter combinations, not frame splits.
    heldout=[[475,575,810,110,500],[525,625,840,110,500],[480,625,820,110,500],[520,575,830,110,500]]
    # Distances/normal directions are predictions from old hand-eye only.
    poses=sets['four_upstream_fractional_12']
    visibility=[]
    for pulse in poses+heldout:
        camera=fk(pulse)@X
        predicted=(np.linalg.inv(camera)@np.r_[Y[:3,3],1])[:3]
        visibility.append({'pulses':pulse,'historical_point_predicted_camera_xyz_m':predicted.tolist(),
            'predicted_range_m':float(np.linalg.norm(predicted)),
            'positive_camera_z':bool(predicted[2]>0),'fov_or_collision_clearance_verified':False})
    return {'schema':'aurora-calibration-observability-design-v1','robot_contacted':False,
        'calibration_fitted':False,'execution_allowed':False,'new_hardware_queries':0,
        'synthetic_data':True,'coordinate_scale_m':SCALE_M,
        'assumptions':['perfect rigid board and camera','ideal calibrated RGB pose with metric scale',
            'SDK link lengths and relative axes exact','nominal camera transform used for design only',
            'ID2 held500 upstream camera reference','independent board/base pose unknown'],
        'designs':summaries,'constructive_gauge_check':{'perturbation_deg':7.,
            'q1_zero_can_be_absorbed_by_unknown_board_pose':max(q1_error)<1e-10,
            'q1_gauge_max_abs_error':max(q1_error),
            'q4_zero_can_be_absorbed_by_handeye_with_fixed_id2':max(q4_error)<1e-10,
            'q4_gauge_max_abs_error':max(q4_error)},
        'hypothetical_blind_distinct_poses':heldout,
        'nominal_old_handeye_point_predictions':visibility,
        'safety_or_visibility_verified':False,'selected_executable_pose_sequence':None,
        'board_pose_or_size_measured':False,'current_scene_suitable_for_metric_calibration':False,
        'reasons_current_scene_is_not_metric_ground_truth':['two arbitrary shapes have no known metric target geometry',
            'transparent acrylic introduces possible reflection/refraction/depth bias',
            'board motion relative to physical base has no independent monitor'],
        'conclusions':['Single-axis data remains degenerate even with more static frames.',
            'Wider multi-axis excitation improves ideal handeye observability but does not establish physical repeatability.',
            'Keeping terminal upstream ID3 fixed adds an internal-joint-zero ambiguity in the tested design; varying all four upstream joints removes it in the ideal model.',
            'Unknown fixed board plus handeye cannot identify both base yaw zero and terminal upstream pitch zero separately.',
            'Known independent board orientation/base reference or independent joint-angle evidence is required to break those gauges.',
            'Fitting a new extrinsic may absorb fixed zero errors rather than establish true physical zeros.',
            'No motion sequence is approved by this mathematical design.'],
        'sources':[digest(x) for x in (cam,capture,DATA/'aurora_chain_sources_v1/live_transform.py')],
        'fk_archive_regression':{k:v for k,v in reg.items() if k not in ('rows','sources')}}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    r=design();a.output.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    for d in r['designs']:
        print(d['label'],'rank X/Y',d['handeye_and_unknown_fixed_board']['rank_relative_1e7'],
              '/',d['handeye_and_unknown_fixed_board']['unknown_columns'],
              'X/Y+4zeros',d['plus_zero_q1_q2_q3_q4']['rank_relative_1e7'],'/16',
              'X/Y+2zeros',d['plus_zero_q2_q3_only']['rank_relative_1e7'],'/14',
              'condition',d['handeye_and_unknown_fixed_board']['condition_number_if_full_rank'])
    print(r['constructive_gauge_check'])


if __name__=='__main__':main()
