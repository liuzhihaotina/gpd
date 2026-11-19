#!/usr/bin/env python3
"""Fuse two depth-only target clusters in base frame, read-only.

Inputs are independently audited target cluster points and capture-time FK
poses. No RGB, object dimensions, IK, servo publisher, or grasp authorization.
The output is a fused visible-surface envelope, not a completed object model.
"""
from __future__ import annotations
import argparse, hashlib, json
from pathlib import Path
import numpy as np
import yaml


def rigid_from_pose(values):
    values=np.asarray(values,dtype=float)
    if values.shape!=(7,) or not np.isfinite(values).all(): raise ValueError('invalid pose')
    x,y,z,w,qx,qy,qz=values; n=np.linalg.norm([w,qx,qy,qz])
    if not .99<=n<=1.01: raise ValueError('invalid quaternion')
    w,qx,qy,qz=np.array([w,qx,qy,qz])/n
    R=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*w),2*(qx*qz+qy*w)],
                [2*(qx*qy+qz*w),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*w)],
                [2*(qx*qz-qy*w),2*(qy*qz+qx*w),1-2*(qx*qx+qy*qy)]])
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=[x,y,z];return T


def transform(points,T): return (T[:3,:3]@points.T).T+T[:3,3]


def voxel_downsample(points,voxel):
    keys=np.floor(points/voxel).astype(np.int64)
    unique, inverse=np.unique(keys,axis=0,return_inverse=True)
    out=np.zeros((len(unique),3),float); counts=np.bincount(inverse)
    for i in range(3):out[:,i]=np.bincount(inverse,weights=points[:,i])/counts
    return out


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--first-npz',type=Path,required=True);ap.add_argument('--second-npz',type=Path,required=True);ap.add_argument('--camera-info',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--voxel-mm',type=float,default=3.)
    args=ap.parse_args()
    if args.output.exists() or args.output.with_suffix('.npz').exists(): ap.error('refuse overwrite')
    cfg=yaml.safe_load(args.camera_info.read_text());hand=np.asarray(cfg['hand2cam_tf_matrix'],float)
    if hand.shape!=(4,4) or not np.isfinite(hand).all():raise SystemExit('invalid hand-eye')
    # Exact capture poses: home FK and second-view FK from verified observation.
    p1=[.13112335668766778,0,.10164082547783326,.8763066800438637,0,.48175367410171527,0]
    p2=[.130074745918039,0,.11258826954570453,.8957117602394129,0,.4446351791849277,0]
    T1=rigid_from_pose(p1)@hand;T2=rigid_from_pose(p2)@hand
    def load(path,prefix):
        z=np.load(path,allow_pickle=False); names=sorted([x for x in z.files if x.startswith('cluster_') and x.endswith('_0')])
        if not names: raise ValueError(prefix+': no target cluster arrays')
        arrays=[np.asarray(z[x],float) for x in names]
        pts=np.vstack(arrays);pts=pts[np.isfinite(pts).all(1)]
        if len(pts)<100:raise ValueError(prefix+': too few target points')
        return pts
    a=load(args.first_npz,'first');b=load(args.second_npz,'second')
    A=transform(a,T1);B=transform(b,T2)
    all_points=np.vstack((A,B));fused=voxel_downsample(all_points,args.voxel_mm/1000)
    # Robust envelope. No hidden-surface completion.
    center=np.median(fused,axis=0);lo=np.percentile(fused,2,axis=0);hi=np.percentile(fused,98,axis=0)
    bbox=hi-lo
    source_centers=[np.median(A,axis=0),np.median(B,axis=0)]
    result={'schema':'orange-two-view-depth-fusion-v1','first_points':len(A),'second_points':len(B),'fused_points':len(fused),
            'capture_poses_fk_xyz_quaternion_wxyz':[p1,p2],
            'hand_eye_source':str(args.camera_info.resolve()),
            'center_base_visible_surface_m':center.tolist(),
            'visible_surface_percentile_bbox_base_m':[lo.tolist(),hi.tolist()],
            'visible_surface_spans_base_m':bbox.tolist(),
            'source_visible_centers_base_m':[x.tolist() for x in source_centers],
            'source_center_disagreement_m':(source_centers[1]-source_centers[0]).tolist(),
            'downsample_voxel_m':args.voxel_mm/1000,
            'rgb_used':False,'color_threshold_used':False,'user_size_prior_used':False,'user_height_prior_used':False,
            'hidden_surface_completed':False,'sphere_assumed':False,'servo_command_sent':False,
            'execution_allowed':False,'grasp_ready':False,
            'limitations':['hand-eye absolute accuracy not independently validated for orange view',
                          'fused points are only observed surfaces',
                          'bbox is not full diameter or contact width',
                          'camera views were not registered by object overlap optimization',
                          'TCP, gripper opening and gentle contact stop remain unverified']}
    result['source_sha256']=[hashlib.sha256(args.first_npz.read_bytes()).hexdigest(),hashlib.sha256(args.second_npz.read_bytes()).hexdigest()]
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2)+'\n')
    np.savez_compressed(args.output.with_suffix('.npz'),fused_base=fused,first_base=A,second_base=B)
    print(json.dumps(result,indent=2));return 0
if __name__=='__main__':raise SystemExit(main())
