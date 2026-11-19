#!/usr/bin/env python3
"""Replay local Aurora static NPZ capture; compare edges/centers and draw evidence.

User grid/edge labels are independent checks only. No ROS, SSH, IK or motion.
The old XY correction belongs to the old silhouette estimator; it must not be
silently deployed on a new top-face center estimator.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import yaml
from PIL import Image, ImageDraw
from perception_to_base import quaternion_matrix, apply_plane_correction
from red_cube_geometry import top_rectangle, transform_top_edges


def red_component(rgb):
    r,g,b=rgb.astype(float).transpose(2,0,1)
    mask=(r>90)&(r>1.35*g)&(r>1.35*b)&(r-g>25)
    seen=np.zeros(mask.shape,bool);best=[]
    for y,x in zip(*np.where(mask)):
        if seen[y,x]:continue
        stack=[(int(y),int(x))];seen[y,x]=True;group=[]
        while stack:
            yy,xx=stack.pop();group.append((yy,xx))
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                a,c=yy+dy,xx+dx
                if 0<=a<mask.shape[0] and 0<=c<mask.shape[1] and mask[a,c] and not seen[a,c]:
                    seen[a,c]=True;stack.append((a,c))
        if len(group)>len(best):best=group
    output=np.zeros_like(mask)
    if best:
        yy,xx=zip(*best);output[yy,xx]=True
    return output


def project(points,K):
    points=np.asarray(points)
    uv=points[:,:2]/points[:,2,None]
    return uv*np.array([K[0,0],K[1,1]])+K[:2,2]


def replay(raw, expected_height=.028, tolerance=.004):
    points=raw['points'];rgb=raw['rgb'];K=raw['K'];n=raw['table_normal'];d=float(raw['table_plane_d'])
    mask=red_component(rgb)
    uv=project(points,K);pixel=np.rint(uv).astype(int)
    visible=(points[:,2]>.01)&(pixel[:,0]>=0)&(pixel[:,0]<rgb.shape[1])&(pixel[:,1]>=0)&(pixel[:,1]<rgb.shape[0])
    red=np.zeros(len(points),bool);ii=np.flatnonzero(visible)
    red[ii]=mask[pixel[ii,1],pixel[ii,0]]
    height=-(points@n+d)
    top=red&(abs(height-expected_height)<=tolerance)
    geometry=top_rectangle(points[top],n)
    return geometry,top,mask,height


def audit(capture, camera_info, correction, output):
    pose=json.loads((capture/'pose.json').read_text());base=json.loads((capture/'base.json').read_text())
    endpoint=pose['arm_state']['endpoint_pose_xyz_quaternion_wxyz']
    E=quaternion_matrix(*endpoint[4:],endpoint[3]);E[:3,3]=endpoint[:3]
    T=E@np.array(yaml.safe_load(camera_info.read_text())['hand2cam_tf_matrix'])
    records=[];diagnostics=[];centers=[];normals=[]
    for sample in pose['samples']:
        path=capture/sample['raw_npz']
        with np.load(path) as bundle:
            raw={key:bundle[key] for key in bundle.files}
        geometry,top,mask,height=replay(raw);diagnostics.append(geometry)
        # Candidate comparison uses same half-height prior to isolate the center
        # estimator change. It does not recalibrate the old empirical correction.
        center_camera=np.array(geometry['center_top_camera_m'])+raw['table_normal']*.014
        raw_center=(T@np.r_[center_camera,1])[:3]
        hypothetical_xy,_=apply_plane_correction(raw_center[:2],correction)
        centers.append(hypothetical_xy)
        nbase=T[:3,:3]@raw['table_normal'];normals.append(nbase)
        old=np.array(sample['cube_top_diagnostic']['corners_top_camera_m'])
        new=np.array(geometry['corners_top_camera_m'])
        # Hull rectangle representation may start at a different corner; compare
        # every corner to nearest archived corner, not array element ordering.
        max_replay_error=float(np.max(np.min(np.linalg.norm(new[:,None]-old[None,:],axis=2),axis=1)))
        records.append({'source':str(path),'source_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'raw_arm_pulses_id6_to_id1':raw['arm_pulses'].tolist(),
            'raw_rgb_cloud_stamp_gap_s':abs(float(raw['rgb_stamp'][0]-raw['cloud_stamp'][0])+
                float(raw['rgb_stamp'][1]-raw['cloud_stamp'][1])*1e-9),
            'observed_side_lengths_mm':(np.array(geometry['observed_sides_m'])*1000).tolist(),
            'support_normal_base':nbase.tolist(),
            'support_tilt_from_base_vertical_deg':float(np.degrees(np.arccos(np.clip(abs(nbase[2]),0,1)))),
            'top_height_median_mm':float(np.median(height[top])*1000),
            'geometry_checks_passed':geometry['geometry_checks_passed'],
            'central_edge_support_counts':geometry['central_edge_support_counts'],
            'replay_max_corner_difference_m':max_replay_error,
            'top_center_raw_base_m':raw_center.tolist(),
            'top_center_with_legacy_correction_diagnostic_only_xy_m':hypothetical_xy.tolist()})
        if len(records)==1:
            image=Image.fromarray(raw['rgb']);draw=ImageDraw.Draw(image)
            corners=project(new,raw['K']);outline=[tuple(p) for p in corners]
            draw.line(outline+[outline[0]],fill='#00ffff',width=2)
            yy,xx=np.where(mask);centroid=np.array([xx.mean(),yy.mean()])
            top_pixel=project(np.array([geometry['center_top_camera_m']]),raw['K'])[0]
            for point,color,label in ((centroid,'#ffdd00','silhouette'),(top_pixel,'#00ffff','top rectangle')):
                x,y=point;draw.ellipse([x-3,y-3,x+3,y+3],outline=color,width=2)
                draw.text((x+7,y-5),label,fill=color)
            draw.text((8,8),'cyan: depth-supported top; yellow: full red silhouette',fill='white')
            image.save(output/'top_overlay.png')
            crop=(max(0,int(xx.min())-25),max(0,int(yy.min())-25),
                  min(image.width,int(xx.max())+100),min(image.height,int(yy.max())+30))
            image.crop(crop).resize(((crop[2]-crop[0])*3,(crop[3]-crop[1])*3)).save(output/'top_crop.png')
            # Side-inclusive red mask vs top depth band: no latent image axes or
            # target coordinates enter this rendering.
            evidence=np.asarray(image).copy()
            pix=np.rint(project(raw['points'][top],raw['K'])).astype(int)
            ok=(pix[:,0]>=0)&(pix[:,0]<image.width)&(pix[:,1]>=0)&(pix[:,1]<image.height)
            pix=pix[ok];evidence[pix[:,1],pix[:,0]]=[0,255,255]
            Image.fromarray(evidence).save(output/'top_point_support.png')
    edge_report=transform_top_edges(diagnostics,T)
    silhouette=np.array(base['center_base_corrected_m'][:2]);fixed=np.array([.04542548833,.03617133410])
    check=np.array([.140,.040]);relative=(silhouette-fixed)*1000
    top_center=np.median(centers,axis=0)
    return {'schema':'aurora-static-cube-replay-audit-v1','capture_dir':str(capture),
        'camera_info_sha256':hashlib.sha256(camera_info.read_bytes()).hexdigest(),
        'legacy_xy_correction_sha256':hashlib.sha256(correction.read_bytes()).hexdigest(),
        'input_sample_quality':pose['quality'],'raw_frames':records,
        'edge_diagnostic':edge_report,
        'edge_independent_field_check':{'operator_report':'one cube edge parallel base Y',
            'nominal_check_edge_groups_deg':[0,90],
            'algorithm_input_used_field_direction':False},
        'legacy_silhouette_position_check':{'corrected_center_base_xy_m':silhouette.tolist(),
            'grid_forward_left_mm':relative.tolist(),'operator_coarse_grid_check_mm':[140,40],
            'visual_minus_coarse_grid_check_mm':(relative-check*1000).tolist(),
            'difference_norm_mm':float(np.linalg.norm(silhouette-fixed-check)*1000),
            'manual_grid_used_as_target':False},
        'center_estimator_change_sensitivity':{
            'candidate_top_center_with_legacy_correction_diagnostic_only_xy_m':top_center.tolist(),
            'candidate_minus_legacy_silhouette_mm':((top_center-silhouette)*1000).tolist(),
            'legacy_calibration_valid_for_changed_estimator':False,
            'new_position_estimator_deployed':False},
        'median_support_tilt_from_base_vertical_deg':float(np.median([r['support_tilt_from_base_vertical_deg'] for r in records])),
        'same_frame_full_3d_pca_base_xy_deg_mod180':base['object_yaw_base_deg']%180,
        'conclusions':['Depth-supported top edges closely agree with independent user Y-parallel check in this scene.',
            'One scene checks this sample; it does not validate arbitrary rotation accuracy or physical gripper axis.',
            'PCA direction differs from actual rectangle edges and must not drive cube wrist orientation.',
            'Legacy silhouette center includes visible side faces; changed top-center estimator cannot reuse its empirical correction as if validated.',
            'Camera/base support-normal tilt persists; no new calibration or OFFSET is deployed.'],
        'execution_allowed':False,'servo_command_sent':False,'calibration_modified':False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args()
    args.output_dir.mkdir(parents=True,exist_ok=False)
    here=Path(__file__).resolve().parent
    result=audit(args.capture,here.parents[1]/'received/camera_info.yaml',
                 here.parent/'data/perception_plane_correction_v1.json',args.output_dir)
    (args.output_dir/'audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(json.dumps({key:value for key,value in result.items() if key!='raw_frames'},ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
