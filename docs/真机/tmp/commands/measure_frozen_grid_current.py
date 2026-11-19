#!/usr/bin/env python3
"""Measure red top in frozen grid; local support only for separate height."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import yaml
from PIL import Image,ImageDraw
from audit_aurora_hardware_fk_sensitivity import archived_matrix
from audit_depth_tabletop_readonly import fit_support
from red_cube_geometry import top_rectangle


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True)
    f=parser.parse_args().capture
    if (f/'position_result.json').exists():raise ValueError('refuse overwrite')
    anchor=Path('/ws/docs/真机/tmp/data/aurora_cloud_fixed_corner_20261022_105757')
    tf=anchor/'display_leveled_transform.json';m=json.loads(tf.read_text())
    cam=Path('/ws/docs/真机/received/camera_info.yaml')
    assert hashlib.sha256(cam.read_bytes()).hexdigest()==json.loads((anchor/'visualization.json').read_text())['source_hashes'][str(cam)]
    T=archived_matrix(json.loads((anchor/'capture.json').read_text())['cached_fk_xyz_wxyz'])@np.array(yaml.safe_load(cam.read_text())['hand2cam_tf_matrix'])
    R=np.array(m['rotation_base_components_to_display']);A=R@T[:3,:3];b=R@(T[:3,3]-m['origin_base_model_m'])
    with np.load(f/'frame.npz') as z:p=z['points'];K=z['K'];D=z['D'];rgb=z['rgb']
    with np.load(anchor/'frame.npz') as z:
        if not np.array_equal(K,z['K']) or not np.array_equal(D,z['D']):raise ValueError('camera intrinsics changed')
    good=np.isfinite(p).all(axis=1)&(p[:,2]>.06)&(p[:,2]<.8);p=p[good]
    uv=np.rint(p[:,:2]/p[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0]);p=p[good];uv=uv[good]
    col=rgb[uv[:,1],uv[:,0]].astype(float)
    red=(col[:,0]>90)&(col[:,0]>1.35*col[:,1])&(col[:,0]>1.35*col[:,2])&(col[:,0]-col[:,1]>25)
    if red.sum()<100:raise ValueError('too few red depth returns')
    q=(p@A.T+b)*1000;med=float(np.median(q[red,2]));mask=red&(abs(q[:,2]-med)<2)
    g=top_rectangle(p[mask],A[2]);center=np.array(g['center_top_camera_m']);xyz=(A@center+b)*1000
    nc,dc,rms,fraction=fit_support(p[~red],iterations=160);n=A@nc;d=dc-n@b
    if n[2]<0:n=-n;d=-d
    angle=float(np.degrees(np.arccos(np.clip(n[2],-1,1))))
    table_z=-(n[0]*xyz[0]+n[1]*xyz[1]+1000*d)/n[2]
    height=float(n@xyz+1000*d)
    result={'schema':'frozen-coordinate-repeat-measurement-v1',
        'frozen_transform_sha256':hashlib.sha256(tf.read_bytes()).hexdigest(),
        'top_center_xyz_mm':xyz.tolist(),'top_points':int(mask.sum()),'top_geometry':g,
        'center_method':'dominant_red_depth_Z_cluster_median_plusminus2mm; same as previous provisional reading',
        'current_table_z_at_object_xy_mm':float(table_z),
        'top_height_perpendicular_to_current_table_mm':height,
        'support_normal_in_frozen_axes':n.tolist(),'support_tilt_to_frozen_Z_deg':angle,
        'support_fit_rms_mm':rms*1000,'transform_refitted':False,
        'current_cached_fk_used_for_transform':False,'actual_camera_pose_verified':False,
        'support_consistency_screen_passed':bool(angle<.5 and abs(d*1000)<2),
        'new_position_label_used_for_fit':False,'execution_allowed':False,
        'servo_command_sent':False,'hardware_queries':0}
    (f/'position_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    im=Image.fromarray(rgb);dr=ImageDraw.Draw(im)
    corners=np.array(g['corners_top_camera_m']);uv=corners[:,:2]/corners[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]
    dr.line([tuple(x) for x in uv]+[tuple(uv[0])],fill='cyan',width=2)
    cp=center[:2]/center[2]*[K[0,0],K[1,1]]+K[:2,2]
    dr.ellipse([cp[0]-4,cp[1]-4,cp[0]+4,cp[1]+4],outline='yellow',width=2)
    dr.text((12,12),'Frozen XYZ mm: '+', '.join(f'{v:.1f}' for v in xyz),fill='yellow')
    dr.text((12,30),f'Local top-to-table height: {height:.2f} mm; transform unchanged',fill='yellow')
    im.save(f/'top_center_marked.png');print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
