#!/usr/bin/env python3
"""Compare fixed pixel support ROIs in two archived camera-frame clouds.
No coordinate re-fit or robot contact. Plane change is not physical table motion.
"""
import hashlib,json
from pathlib import Path
import numpy as np
from audit_depth_tabletop_readonly import fit_support

D=Path('/ws/docs/真机/tmp/data')
OLD=D/'aurora_cloud_fixed_corner_20261022_105757'
NEW=D/'aurora_frozen_grid_blind_20261022_125922'
ROIS={'bare_left':[20,90,75,290],'bare_top':[120,10,580,55],
      'common_grid_lower':[310,270,500,340],'common_grid_middle':[310,100,440,230],
      'bare_upper_left':[85,15,240,65]}


def prepare(folder):
    with np.load(folder/'frame.npz') as z:p=z['points'].astype(float);K=z['K'];dist=z['D'];rgb=z['rgb']
    good=np.isfinite(p).all(axis=1)&(p[:,2]>.06)&(p[:,2]<.8);p=p[good]
    uv=np.rint(p[:,:2]/p[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<640)&(uv[:,1]>=0)&(uv[:,1]<400);p=p[good];uv=uv[good]
    c=rgb[uv[:,1],uv[:,0]].astype(float)
    red=(c[:,0]>90)&(c[:,0]>1.35*c[:,1])&(c[:,0]>1.35*c[:,2])&(c[:,0]-c[:,1]>25)
    return p,uv,red,K,dist


def plane(p):
    n,d,rms,f=fit_support(p,iterations=200)
    return n,d,{'normal_camera':n.tolist(),'d_camera_m':d,'rms_mm':rms*1000,'inlier_fraction':f,'point_count':len(p)}


def main():
    arrays=[prepare(x) for x in (OLD,NEW)];results=[]
    for name,box in {'global':[0,0,640,400],**ROIS}.items():
        row={'roi':name,'pixel_xyxy':box};fits=[]
        for label,data in zip(('old','new'),arrays):
            p,uv,red,K,dist=data;x0,y0,x1,y1=box
            mask=(uv[:,0]>=x0)&(uv[:,0]<x1)&(uv[:,1]>=y0)&(uv[:,1]<y1)&~red
            try:n,d,public=plane(p[mask]);fits.append((n,d));row[label]=public
            except ValueError as exc:row[label]={'unmeasurable':str(exc)};fits.append(None)
        if all(f is not None for f in fits):
            (n0,d0),(n1,d1)=fits
            if n0@n1<0:n1=-n1;d1=-d1
            row['normal_gap_deg']=float(np.degrees(np.arccos(np.clip(n0@n1,-1,1))))
            row['d_new_minus_old_mm']=float((d1-d0)*1000)
            # Same camera rays isolate observation change, not material point displacement.
            x0,y0,x1,y1=box;K=arrays[0][3];u=(x0+x1)/2;v=(y0+y1)/2
            ray=np.array([(u-K[0,2])/K[0,0],(v-K[1,2])/K[1,1],1.])
            z0=-d0/(n0@ray);z1=-d1/(n1@ray)
            row['same_center_camera_ray_depth_delta_mm']=float((z1-z0)*1000)
        results.append(row)
    n0,d0,_=plane(arrays[0][0][~arrays[0][2]])
    n1,d1,_=plane(arrays[1][0][~arrays[1][2]])
    # ROI aggregation is diagnostic; different pixels may hit different paper surfaces.
    report={'schema':'two-capture-support-change-roi-v1',
        'intrinsics_K_equal':bool(np.array_equal(arrays[0][3],arrays[1][3])),
        'distortion_D_equal':bool(np.array_equal(arrays[0][4],arrays[1][4])),
        'rois':results,'physical_table_height_change_established':False,
        'camera_motion_uniquely_identified':False,'new_coordinate_transform_applied':False,
        'robot_contacted':False,'sources':[{'path':str(x/'frame.npz'),'sha256':hashlib.sha256((x/'frame.npz').read_bytes()).hexdigest()} for x in (OLD,NEW)]}
    (NEW/'support_change_roi_audit.json').write_text(json.dumps(report,indent=2)+'\n')
    for r in results:print(r['roi'],'angle',r.get('normal_gap_deg'),'d',r.get('d_new_minus_old_mm'),'rayz',r.get('same_center_camera_ray_depth_delta_mm'),r['old'].get('unmeasurable'),r['new'].get('unmeasurable'))
    print('K/D equal',report['intrinsics_K_equal'],report['distortion_D_equal'])


if __name__=='__main__':main()
