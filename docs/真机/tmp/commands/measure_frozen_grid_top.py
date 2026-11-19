#!/usr/bin/env python3
"""Blind point measurement using frozen camera-to-user-frame; no refitting axes.

New support fit is diagnostic only. Fixed-camera assumption must be explicit
when controller reboots or cache is initialized independently of hardware.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import yaml
from PIL import Image,ImageDraw
from audit_aurora_hardware_fk_sensitivity import archived_matrix
from audit_depth_tabletop_readonly import fit_support
from red_cube_geometry import top_rectangle


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True);args=p.parse_args();f=args.capture
    anchor=Path('/ws/docs/真机/tmp/data/aurora_cloud_fixed_corner_20261022_105757')
    tpath=anchor/'display_leveled_transform.json';frozen=json.loads(tpath.read_text());old=json.loads((anchor/'capture.json').read_text())
    cam=Path('/ws/docs/真机/received/camera_info.yaml');T=archived_matrix(old['cached_fk_xyz_wxyz'])@np.array(yaml.safe_load(cam.read_text())['hand2cam_tf_matrix'])
    R=np.array(frozen['rotation_base_components_to_display']);origin=np.array(frozen['origin_base_model_m'])
    A=R@T[:3,:3];b=R@(T[:3,3]-origin)
    with np.load(f/'frame.npz') as z:pts=z['points'].copy();rgb=z['rgb'].copy();K=z['K'].copy()
    valid=np.isfinite(pts).all(axis=1)&(pts[:,2]>.06)&(pts[:,2]<.8);pts=pts[valid]
    uv=np.rint(pts[:,:2]/pts[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0]);pts=pts[good];uv=uv[good];colors=rgb[uv[:,1],uv[:,0]]
    red=(colors[:,0]>90)&(colors[:,0]>1.35*colors[:,1])&(colors[:,0]>1.35*colors[:,2])&(colors[:,0].astype(float)-colors[:,1]>25)
    display=(pts@A.T+b)*1000
    nnew,dnew,rms,frac=fit_support(pts[~red],iterations=160)
    frozen_n=A[2,:];frozen_d=b[2]
    if nnew@frozen_n<0:nnew=-nnew;dnew=-dnew
    angle=float(np.degrees(np.arccos(np.clip(nnew@frozen_n/(np.linalg.norm(nnew)*np.linalg.norm(frozen_n)),-1,1))))
    distance_mm=float(abs(dnew-frozen_d)*1000)
    mask=red&(display[:,2]>=24)&(display[:,2]<=32)
    geometry=top_rectangle(pts[mask],frozen_n)
    center=np.array(geometry['center_top_camera_m']);coords=(A@center+b)*1000
    result={'schema':'frozen-grid-blind-top-measurement-v1','source_capture':str(f),'frozen_anchor_capture':str(anchor),
        'red_top_center_xyz_mm':coords.tolist(),'top_points':int(mask.sum()),'top_geometry':geometry,
        'current_support_vs_frozen_plane_angle_deg':angle,'current_support_vs_frozen_plane_d_gap_mm':distance_mm,
        'new_support_fit_used_to_modify_coordinates':False,'new_label_used_for_fit':False,
        'frozen_camera_to_grid_rotation':A.tolist(),'frozen_camera_to_grid_translation_m':b.tolist(),
        'new_controller_cache_fk_used':False,'camera_fixed_pose_assumed':True,'physical_camera_pose_verified':False,
        'plane_agreement_does_not_exclude_in_plane_camera_motion':True,
        'support_consistency_screen_passed':bool(angle<.5 and distance_mm<2),
        'robot_contacted_by_analysis':False,'servo_command_sent':False,'production_calibration_changed':False,
        'source_hashes':{str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in [f/'frame.npz',f/'capture.json',tpath,anchor/'capture.json',cam]}}
    if not result['support_consistency_screen_passed']:raise RuntimeError('frozen plane mismatch; coordinates withheld')
    (f/'blind_top_coordinates.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    image=Image.fromarray(rgb);draw=ImageDraw.Draw(image)
    corners=np.array(geometry['corners_top_camera_m']);pix=corners[:,:2]/corners[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]
    draw.line([tuple(x) for x in pix]+[tuple(pix[0])],fill='cyan',width=2)
    c=center[:2]/center[2]*[K[0,0],K[1,1]]+K[:2,2];x,y=c
    draw.ellipse([x-4,y-4,x+4,y+4],outline='yellow',width=2)
    draw.text((15,15),'FROZEN AXES / fixed camera assumption / no new XY label',fill='yellow')
    draw.text((15,32),'Top center XYZ mm: '+', '.join(f'{x:.1f}' for x in coords),fill='yellow')
    image.save(f/'top_center_marked.png')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
