#!/usr/bin/env python3
"""Offline chain audit: frame semantics, support ROIs, archived RGB PnP/depth.

Never chooses a calibration by making a plane horizontal. No robot I/O.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import yaml
from audit_depth_tabletop_readonly import fit_support,validate_points
from audit_aurora_static_cube import project
from perception_to_base import quaternion_matrix
from aurora_chain_geometry import support_chain_diagnostic

HERE=Path(__file__).resolve().parent


def pose_transform(pose):
    E=quaternion_matrix(*pose[4:],pose[3]);E[:3,3]=pose[:3]
    return E


def line_angle(a,b):
    a=np.asarray(a,float);b=np.asarray(b,float)
    return float(np.degrees(np.arccos(np.clip(abs(a@b)/(np.linalg.norm(a)*np.linalg.norm(b)),0,1))))


def audit(root,capture,camera_info,source_dir):
    H=np.array(yaml.safe_load(camera_info.read_text())['hand2cam_tf_matrix'])
    pose=json.loads((capture/'pose.json').read_text());E=pose_transform(pose['arm_state']['endpoint_pose_xyz_quaternion_wxyz']);M=E@H
    support=support_chain_diagnostic(pose['samples'],M)
    with np.load(capture/'raw/frame_001.npz') as z:
        points=z['points'];uv=project(points,z['K']);ncam=z['table_normal']
    regions=[]
    for name,box in [('paper_front',[130,280,500,390]),('paper_right',[310,160,590,360]),
                     ('paper_far',[270,110,500,210]),('global',[0,0,640,400])]:
        x0,y0,x1,y1=box;mask=(uv[:,0]>x0)&(uv[:,0]<x1)&(uv[:,1]>y0)&(uv[:,1]<y1)
        n,d,rms,fraction=fit_support(points[mask],iterations=160)
        base_n=M[:3,:3]@n
        regions.append({'label':name,'image_box_xyxy':box,'point_count':int(mask.sum()),
            'plane_normal_camera':n.tolist(),'plane_d_camera_m':d,'plane_rms_mm':rms*1000,
            'plane_inlier_fraction':fraction,'base_normal':base_n.tolist(),
            'tilt_from_base_vertical_deg':line_angle(base_n,[0,0,1])})
    variants=[]
    for name,rotation in [('E_H',E[:3,:3]@H[:3,:3]),
                         ('E_H_inverse',E[:3,:3]@H[:3,:3].T),
                         ('E_inverse_H',E[:3,:3].T@H[:3,:3]),
                         ('E_inverse_H_inverse',E[:3,:3].T@H[:3,:3].T)]:
        variants.append({'hypothesis':name,'base_normal':(rotation@ncam).tolist(),
                         'tilt_from_base_vertical_deg':line_angle(rotation@ncam,[0,0,1]),
                         'deployed':False})
    markers=[]
    for p in sorted(root.glob('aurora_marker*/pnp_diagnostic.json')):
        rp=p.parent/'report.json'
        if not rp.exists():continue
        r=json.loads(rp.read_text());frame=r['frames'][0];pn=json.loads(p.read_text())
        pf=next((x for x in pn['frames'] if x['index']==frame['index']),None)
        if pf is None:continue
        cloud=p.parent/frame['cloud']
        with np.load(cloud) as bundle:n,d,rms,fraction=fit_support(validate_points(bundle['points']))
        T=pose_transform(frame['computed_fk_xyz_wxyz'])@H
        branches=[]
        for h in pf['axis_hypotheses']:
            for i,solution in enumerate(h['solutions']):
                nn=np.array(solution['normal_camera'])
                branches.append({'edge_01_m':h['edge_01_m'],'edge_12_m':h['edge_12_m'],
                    'branch_index':i,'image_rms_px':solution['rms_px'],
                    'pnp_normal_camera':nn.tolist(),
                    'pnp_depth_normal_gap_deg':line_angle(nn,n),
                    'pnp_base_vertical_tilt_deg':line_angle(T[:3,:3]@nn,[0,0,1]),
                    'branch_deployed':False})
        markers.append({'directory':str(p.parent),'report_sha256':hashlib.sha256(rp.read_bytes()).hexdigest(),
            'pnp_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),
            'cloud_sha256':hashlib.sha256(cloud.read_bytes()).hexdigest(),
            'pulses':frame['fk_input_id6_to_id2'],'depth_normal_camera':n.tolist(),
            'depth_normal_base':(T[:3,:3]@n).tolist(),
            'depth_base_vertical_tilt_deg':line_angle(T[:3,:3]@n,[0,0,1]),
            'depth_plane_rms_mm':rms*1000,'depth_plane_inlier_fraction':fraction,'pnp_branches':branches,
            'not_a_fixed_marker_calibration_dataset':True})
    manifest=json.loads((source_dir/'manifest.json').read_text())
    for name,entry in manifest.items():
        if hashlib.sha256((source_dir/name).read_bytes()).hexdigest()!=entry['sha256']:
            raise ValueError('source snapshot hash mismatch: '+name)
    return {'schema':'aurora-camera-sdk-chain-audit-v1','capture':str(capture),
        'calibration_sha256':hashlib.sha256(camera_info.read_bytes()).hexdigest(),
        'source_snapshot_manifest':str(source_dir/'manifest.json'),
        'support_camera_base_consistency':support,'independent_support_rois':regions,
        'matrix_inverse_transpose_hypotheses':variants,'historical_rgb_depth_plane_comparison':markers,
        'source_findings':[
            'Robot Aurora launch publishes identity transforms between depth_camera_link, rgb_camera_link and optical aliases.',
            'Do not infer ROS REP-103 axis rotation solely from camera frame names; inspect numeric geometry and launched TF.',
            'Workspace Aurora driver copies SDK x/y/z millimeters to ROS meters without axis permutation; not proof of installed binary identity.',
            'SDK common quaternion routine consumes wxyz, matching archived pose conversion.',
            'URDF camera mount parent is link4, upstream of joint5/ID2; home/reference ID2=500 means this does not explain current tilt.',
            'Original hand2cam maps camera coordinates into SDK reference endpoint; inversion/transposition is not supported by these tests.',
            'Forward kinematics runtime implementation is compiled .so, so its internal frame cannot be proved from Python source alone.'
        ],
        'conclusions':[
            'Support normal tilt persists on separate paper ROIs; dominant-plane misselection is not a sufficient explanation.',
            'Low-image-error PnP normals approximately agree with depth normals while both tilt in base: concern is camera-to-base/reference consistency, not solely depth fitting.',
            'No single inverse/transpose convention tested fixes the tilt; no transform variant was deployed.',
            'A tabletop plane alone cannot identify full camera extrinsic/TCP or distinguish joint-zero, mounting or table-level errors.',
            'No field coordinate or desired edge direction is used to fit a new calibration.'
        ],
        'remaining_unknowns':['physical horizontal alignment of table and SDK base',
            'original hand-eye endpoint reference pose/zero calibration provenance',
            'mount repeatability and depth bias versus robot model error',
            'absolute tabletop-to-base translation and physical grasp TCP'],
        'calibration_cause_uniquely_identified':False,'calibration_modified':False,
        'execution_allowed':False,'servo_command_sent':False}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--sources',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    report=audit(HERE.parent/'data',a.capture,HERE.parents[1]/'received/camera_info.yaml',a.sources)
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Chain audit:',a.output)
    print('ROI tilts:',[(r['label'],round(r['tilt_from_base_vertical_deg'],3)) for r in report['independent_support_rois']])
    print('Archived RGB/depth comparisons:',len(report['historical_rgb_depth_plane_comparison']))


if __name__=='__main__':
    main()
