#!/usr/bin/env python3
"""Offline trimmed point-to-point registration of two orange depth views.

Registration estimates relative disagreement between already transformed views.
It never writes hand-eye calibration, never uses RGB/object dimensions, and
never authorizes motion. Partial-view ICP can be misleading; acceptance is
false unless overlap and residual gates pass.
"""
from __future__ import annotations
import argparse, hashlib, json
from pathlib import Path
import numpy as np


def downsample(p, voxel):
    keys=np.floor(p/voxel).astype(np.int64)
    _,inv=np.unique(keys,axis=0,return_inverse=True)
    n=int(inv.max())+1; out=np.zeros((n,3)); counts=np.bincount(inv)
    for i in range(3): out[:,i]=np.bincount(inv,weights=p[:,i])/counts
    return out


def nearest(source, target, chunk=512):
    ids=np.empty(len(source),dtype=np.int64); dist2=np.empty(len(source))
    for start in range(0,len(source),chunk):
        s=source[start:start+chunk]
        d=np.sum((s[:,None,:]-target[None,:,:])**2,axis=2)
        j=np.argmin(d,axis=1); ids[start:start+len(s)]=j;dist2[start:start+len(s)]=d[np.arange(len(s)),j]
    return ids,dist2


def rigid_fit(src,dst):
    cs=src.mean(0);cd=dst.mean(0); H=(src-cs).T@(dst-cd)
    u,_,vt=np.linalg.svd(H); R=vt.T@u.T
    if np.linalg.det(R)<0: vt[-1]*=-1;R=vt.T@u.T
    t=cd-R@cs;T=np.eye(4);T[:3,:3]=R;T[:3,3]=t;return T


def icp(source,target,voxel=.004,iterations=30,trim=.75,max_pair=.015):
    s=downsample(source,voxel);t=downsample(target,voxel); T=np.eye(4); current=s.copy(); history=[]
    for _ in range(iterations):
        ids,d2=nearest(current,t); order=np.argsort(d2); keep=order[:max(20,int(len(order)*trim))]
        if np.sqrt(np.median(d2[keep]))>max_pair: break
        step=rigid_fit(current[keep],t[ids[keep]])
        current=(step[:3,:3]@current.T).T+step[:3,3];T=step@T
        rms=float(np.sqrt(np.mean(d2[keep])));med=float(np.sqrt(np.median(d2[keep])))
        history.append({'kept':len(keep),'rms_m':rms,'median_m':med,'max_kept_m':float(np.sqrt(d2[keep[-1]]))})
        if np.linalg.norm(step[:3,3])<1e-5 and np.degrees(np.arccos(np.clip((np.trace(step[:3,:3])-1)/2,-1,1)))<.01:break
    ids,d2=nearest(current,t);order=np.argsort(d2);keep=order[:max(20,int(len(order)*trim))]
    return {'transform_source_to_target':T.tolist(),'source_points':len(s),'target_points':len(t),
            'initial_nearest_median_m':float(np.sqrt(np.median(nearest(s,t)[1]))),
            'final_kept_count':len(keep),'final_rms_m':float(np.sqrt(np.mean(d2[keep]))),
            'final_median_m':float(np.sqrt(np.median(d2[keep]))),
            'final_inlier_fraction':float(len(keep)/len(s)),'history':history,
            'registered_source':current,'target':t}


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--fusion-npz',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--voxel-mm',type=float,default=4.);args=ap.parse_args()
    if args.output.exists() or args.output.with_suffix('.npz').exists():ap.error('refuse overwrite')
    with np.load(args.fusion_npz,allow_pickle=False) as z:
        a=np.asarray(z['first_base'],float);b=np.asarray(z['second_base'],float)
    if len(a)<100 or len(b)<100:raise SystemExit('too few transformed points')
    r=icp(b,a,args.voxel_mm/1000)
    T=np.asarray(r.pop('transform_source_to_target')); registered=r.pop('registered_source');target=r.pop('target')
    before=np.vstack((a,b));after=np.vstack((a,registered));
    result={'schema':'orange-two-view-registration-v1','input':str(args.fusion_npz.resolve()),
            'source_sha256':hashlib.sha256(args.fusion_npz.read_bytes()).hexdigest(),
            'registration':r,'relative_correction_only':True,'writes_hand_eye':False,
            'rgb_used':False,'color_threshold_used':False,'user_size_prior_used':False,
            'servo_command_sent':False,'execution_allowed':False,'grasp_ready':False,
            'acceptance':{'passed':False,'reason':'relative ICP residual is diagnostic; no independent geometric truth'},
            'limitations':['partial surfaces can create false ICP minima','overlap was not independently verified',
                          'relative correction cannot prove absolute base accuracy','no TCP/gripper/contact model']}
    # Report robust envelopes before/after, but retain source view corrections separately.
    result['visible_envelope_before_m']=(np.percentile(before, [2,98],axis=0)).tolist()
    result['visible_envelope_after_relative_registration_m']=(np.percentile(after,[2,98],axis=0)).tolist()
    result['relative_transform_source_second_to_first_base']=T.tolist()
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2)+'\n')
    np.savez_compressed(args.output.with_suffix('.npz'),first_base=a,second_base=b,second_registered_to_first=registered,relative_transform=T)
    print(json.dumps(result,indent=2));return 0
if __name__=='__main__':raise SystemExit(main())
