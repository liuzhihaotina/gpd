#!/usr/bin/env python3
"""Offline RGB/depth window comparison in the camera frame, not robot calibration.

Paper registration excludes red target. Silhouette changes after registration
are image diagnostics, not contact centers. Depth statistics cannot isolate
camera, paper or robot motion, and sub-mm fits are not sub-mm accuracy proof.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image
from audit_depth_tabletop_readonly import fit_support, validate_points
from audit_aurora_static_cube import project, red_component
from red_cube_geometry import top_rectangle

REGIONS={'paper_front':(130,280,500,350), 'paper_right':(310,160,590,330),
         'paper_far':(280,110,500,190)}


def transform_pixels(points,H):
    points=np.asarray(points,float);H=np.asarray(H,float)
    if points.ndim!=2 or points.shape[1]!=2 or H.shape!=(3,3) or not np.isfinite(H).all():
        raise ValueError('expected Nx2 pixels and finite homography')
    q=np.column_stack((points,np.ones(len(points))))@H.T
    if np.any(abs(q[:,2])<1e-10):raise ValueError('projection at infinity')
    return q[:,:2]/q[:,2,None]


def mask_alignment(reference_mask,target_mask,H):
    """Independent color evidence; not used to fit paper homography."""
    a=np.asarray(reference_mask,bool);b=np.asarray(target_mask,bool)
    if a.shape!=b.shape or a.ndim!=2 or not a.any() or not b.any():
        raise ValueError('nonempty equal masks required')
    ay,ax=np.where(a);by,bx=np.where(b)
    predicted_center=transform_pixels(np.array([[ax.mean(),ay.mean()]]),H)[0]
    center=np.array([bx.mean(),by.mean()])
    # Inverse-map source mask into target frame, nearest-neighbor, no filling.
    yy,xx=np.indices(a.shape);target_grid=np.column_stack((xx.ravel(),yy.ravel()))
    src=np.rint(transform_pixels(target_grid,np.linalg.inv(H))).astype(int)
    valid=(src[:,0]>=0)&(src[:,0]<a.shape[1])&(src[:,1]>=0)&(src[:,1]<a.shape[0])
    warp=np.zeros(a.size,bool);ii=np.flatnonzero(valid);warp[ii]=a[src[ii,1],src[ii,0]];warp=warp.reshape(a.shape)
    return {'source_silhouette_centroid_px':[float(ax.mean()),float(ay.mean())],
        'target_silhouette_centroid_px':center.tolist(),
        'source_centroid_mapped_by_paper_H_px':predicted_center.tolist(),
        'target_minus_paper_prediction_px':(center-predicted_center).tolist(),
        'residual_norm_px':float(np.linalg.norm(center-predicted_center)),
        'raw_centroid_shift_norm_px':float(np.linalg.norm(center-[ax.mean(),ay.mean()])),
        'raw_mask_iou':float((a&b).sum()/(a|b).sum()),
        'paper_warped_mask_iou':float((warp&b).sum()/(warp|b).sum()),
        'silhouette_is_grasp_or_top_center':False,
        'height_parallax_or_segmentation_change_excluded':False}


def plane_at_pixel(normal,d,K,pixel):
    n=np.asarray(normal,float);K=np.asarray(K,float);px=np.asarray(pixel,float)
    if n.shape!=(3,) or K.shape!=(3,3) or not np.isfinite(n).all() or not np.isfinite(d):
        raise ValueError('invalid plane')
    ray=np.array([(px[0]-K[0,2])/K[0,0],(px[1]-K[1,2])/K[1,1],1.])
    den=float(n@ray)
    if abs(den)<1e-10:raise ValueError('ray parallel to plane')
    z=-float(d)/den
    if z<=0:raise ValueError('intersection behind camera')
    return z


def frame_geometry(directory,frame):
    path=directory/frame['cloud'];image=directory/frame['image']
    if hashlib.sha256(image.read_bytes()).hexdigest()!=frame['image_sha256']:
        raise ValueError('RGB hash differs')
    with np.load(path,allow_pickle=False) as bundle:pts=validate_points(bundle['points'])
    K=np.asarray(frame['camera_info']['K'],float).reshape(3,3)
    uv=project(pts,K);rgb=np.asarray(Image.open(image).convert('RGB'));mask=red_component(rgb)
    normals=[];regions={}
    for name,(x0,y0,x1,y1) in REGIONS.items():
        inside=(uv[:,0]>x0)&(uv[:,0]<x1)&(uv[:,1]>y0)&(uv[:,1]<y1)
        n,d,rms,fraction=fit_support(pts[inside],iterations=100)
        normals.append(n)
        regions[name]={'point_count':int(inside.sum()),'normal_camera':n.tolist(),
            'plane_d_camera_m':d,'fit_rms_mm':rms*1000,'inlier_fraction':fraction,
            'plane_z_at_common_pixel_mm':plane_at_pixel(n,d,K,[360,260])*1000,
            'evaluation_pixel':[360,260],'pixel_outside_ROI_extrapolation_possible':True}
    n,d,rms,fraction=fit_support(pts,iterations=100)
    # Raw projection matches the current registered cloud convention used by
    # existing sampler; it is not reprojected through a guessed extra TF.
    pixel=np.rint(uv).astype(int)
    valid=(pixel[:,0]>=0)&(pixel[:,0]<rgb.shape[1])&(pixel[:,1]>=0)&(pixel[:,1]<rgb.shape[0])
    red=np.zeros(len(pts),bool);ii=np.flatnonzero(valid);red[ii]=mask[pixel[ii,1],pixel[ii,0]]
    h=-(pts@n+d);positive=h[red&(h>.005)]
    if len(positive)<100:raise ValueError('insufficient red surface depth')
    upper=float(np.quantile(positive,.85))
    top=red&(h>.005)&(abs(h-upper)<.002)
    rectangle=top_rectangle(pts[top],n)
    yy,xx=np.where(mask)
    return {'index':frame['index'],'source_cloud':str(path),'cloud_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'rgb_sha256':frame['image_sha256'],'regions':regions,
        'dominant_support':{'normal_camera':n.tolist(),'d_m':d,'rms_mm':rms*1000},
        'red_silhouette_center_px':[float(xx.mean()),float(yy.mean())],
        'red_silhouette_pixels':len(xx),'red_depth_points':int(red.sum()),
        'observed_red_surface_height_q85_mm':upper*1000,
        'red_surface_band_point_count':int(top.sum()),
        'red_surface_band_rectangle':rectangle,
        'object_size_or_height_prior_used':False,'is_metric_robot_motion':False}


def summarize(frames):
    out={}
    for name in REGIONS:
        n=np.array([f['regions'][name]['normal_camera'] for f in frames]);med=n.mean(0);med/=np.linalg.norm(med)
        z=np.array([f['regions'][name]['plane_z_at_common_pixel_mm'] for f in frames])
        spread=np.degrees(np.arccos(np.clip(n@med,-1,1)))
        out[name]={'mean_unit_normal_camera':med.tolist(),
            'within_window_max_normal_angle_deg':float(spread.max()),
            'z_at_evaluation_pixel_median_mm':float(np.median(z)),
            'within_window_z_range_mm':float(np.ptp(z)),
            'fit_rms_median_mm':float(np.median([f['regions'][name]['fit_rms_mm'] for f in frames]))}
    return {'regions':out,'upper_red_surface_height_median_mm':float(np.median([f['observed_red_surface_height_q85_mm'] for f in frames])),
        'red_silhouette_centroid_median_px':np.median([f['red_silhouette_center_px'] for f in frames],axis=0).tolist()}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--windows',nargs=3,type=Path,required=True)
    p.add_argument('--registration-report',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    windows=[];images=[];reports=[]
    for directory in a.windows:
        report=json.loads((directory/'report.json').read_text());reports.append(report)
        if not report['quality']['accepted']:raise ValueError('rejected capture')
        frames=[frame_geometry(directory,f) for f in report['frames']]
        windows.append({'directory':str(directory),'report_sha256':hashlib.sha256((directory/'report.json').read_bytes()).hexdigest(),
                        'frames':frames,'summary':summarize(frames)})
        f=next(f for f in report['frames'] if f['index']==5)
        images.append(red_component(np.asarray(Image.open(directory/f['image']).convert('RGB'))))
    signature=lambda r:json.dumps({'hash':r['camera_config_sha256'],
                                  'K':r['frames'][0]['camera_info']['K'],'D':r['frames'][0]['camera_info']['D']},sort_keys=True)
    if len({signature(r) for r in reports})!=1:raise ValueError('camera config mismatch')
    registration=json.loads(a.registration_report.read_text());pairs=[]
    for (i,j),entry in zip(((0,1),(1,2),(0,2)),registration['pairs']):
        if Path(entry['from']).resolve()!=a.windows[i].resolve() or Path(entry['to']).resolve()!=a.windows[j].resolve():
            raise ValueError('registration source directory mismatch')
        H=np.array(entry['paper_registration']['image_homography']['data']).reshape(3,3)
        deltas={}
        for name in REGIONS:
            s=windows[i]['summary']['regions'][name];t=windows[j]['summary']['regions'][name]
            angle=float(np.degrees(np.arccos(np.clip(np.dot(s['mean_unit_normal_camera'],t['mean_unit_normal_camera']),-1,1))))
            deltas[name]={'normal_angle_gap_deg':angle,
                'z_at_fixed_pixel_difference_mm':t['z_at_evaluation_pixel_median_mm']-s['z_at_evaluation_pixel_median_mm'],
                'interpretation':'different rays/plane fits, not a rigid displacement estimate'}
        pairs.append({'from':str(a.windows[i]),'to':str(a.windows[j]),'paper_depth_changes':deltas,
                      'red_silhouette_after_paper_registration':mask_alignment(images[i],images[j],H)})
    out={'schema':'aurora-camera-frame-rgb-depth-window-audit-v1','windows':windows,'pairs':pairs,
        'registration_report_sha256':hashlib.sha256(a.registration_report.read_bytes()).hexdigest(),
        'no_new_capture_or_motion':True,'scene_stationarity_independently_verified':False,
        'causal_mechanical_motion_identified':False,'calibration_modified':False,'execution_allowed':False,
        'limitations':['depth frames show roughly 1mm Z quantization; sub-mm plane fits do not certify accuracy',
            'top-band red points are visible surface evidence, not complete object or grasp center',
            'registered projection and original camera intrinsics may retain systematic error',
            'homography and color centroid residuals can include height parallax/lighting/segmentation changes',
            'near-planar depth cannot observe in-plane rigid motion without reliable correspondences',
            'three discrete windows are not continuous drift monitoring']}
    a.output.write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('Saved',a.output)
    for pair in pairs:print(pair['from'].split('/')[-1],pair['to'].split('/')[-1],
        'color residual px',pair['red_silhouette_after_paper_registration']['residual_norm_px'],
        'depth',pair['paper_depth_changes'])


if __name__=='__main__':main()
