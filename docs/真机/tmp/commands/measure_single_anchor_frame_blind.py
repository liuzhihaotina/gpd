#!/usr/bin/env python3
"""Measure blind red top with an explicitly frozen single-anchor frame."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from red_cube_geometry import top_rectangle
from audit_depth_tabletop_readonly import fit_support


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--capture',type=Path,required=True);ap.add_argument('--frame',type=Path,required=True);args=ap.parse_args();folder=args.capture
    if (folder/'position_result.json').exists():raise ValueError('refuse overwrite')
    frame=json.loads(args.frame.read_text());capture=json.loads((folder/'capture.json').read_text())
    if capture['boot_id']!=frame['boot_id']:raise ValueError('new boot; frame reuse requires review')
    A=np.array(frame['rotation_camera_to_user']);b=np.array(frame['translation_camera_to_user_m']);up=np.array(frame['support_plane_camera_normal_up'])
    with np.load(folder/'frame.npz') as z:p=z['points'];K=z['K'];D=z['D'];rgb=z['rgb']
    with np.load(Path(frame['capture'])/'frame.npz') as z:
        if not np.array_equal(K,z['K']) or not np.array_equal(D,z['D']):raise ValueError('intrinsics changed')
    good=np.isfinite(p).all(axis=1)&(p[:,2]>.06)&(p[:,2]<.8);p=p[good]
    uv=np.rint(p[:,:2]/p[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0]);p=p[good];uv=uv[good];c=rgb[uv[:,1],uv[:,0]].astype(float)
    red=(c[:,0]>90)&(c[:,0]>1.35*c[:,1])&(c[:,0]>1.35*c[:,2])&(c[:,0]-c[:,1]>25)
    if red.sum()<100:raise ValueError('too few red returns')
    height=(p@up+frame['support_plane_camera_d_up_m'])*1000
    mask=red&(height>=24)&(height<=34)
    g=top_rectangle(p[mask],up)
    if not g['geometry_checks_passed']:raise ValueError('top rectangle checks failed: '+str(g['rejection_reasons']))
    center=np.array(g['center_top_camera_m']);xyz=(A@center+b)*1000
    n,d,rms,fraction=fit_support(p[~red],iterations=200);n=-n;d=-d
    length=np.linalg.norm(n);n/=length;d/=length
    n_user=A@n;d_user=d-n_user@b
    local_table_z=-(n_user[0]*xyz[0]+n_user[1]*xyz[1]+d_user*1000)/n_user[2]
    result={'schema':'single-anchor-frame-blind-measurement-v1','frozen_frame':str(args.frame),'frozen_frame_sha256':hashlib.sha256(args.frame.read_bytes()).hexdigest(),
        'top_center_xyz_mm':xyz.tolist(),'top_geometry':g,'top_points':int(mask.sum()),
        'table_normal_gap_deg':float(np.degrees(np.arccos(np.clip(up@n,-1,1)))),
        'table_plane_d_change_mm':float((d-frame['support_plane_camera_d_up_m'])*1000),
        'table_fit_rms_mm':rms*1000,'current_table_z_at_object_xy_mm':float(local_table_z),
        'local_top_to_table_height_mm':float(n_user@xyz+d_user*1000),
        'anchor_table_z_mm':frame['table_user_Z_mm'],
        'transform_refitted':False,'current_cached_fk_used':False,'new_position_label_received':False,
        'physical_pose_independently_verified':False,'execution_allowed':False,'servo_command_sent':False,'hardware_queries':0}
    (folder/'position_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    im=Image.fromarray(rgb);dr=ImageDraw.Draw(im);corn=np.array(g['corners_top_camera_m']);uv=corn[:,:2]/corn[:,2,None]*[K[0,0],K[1,1]]+K[:2,2];dr.line([tuple(x) for x in uv]+[tuple(uv[0])],fill='cyan',width=2)
    cp=center[:2]/center[2]*[K[0,0],K[1,1]]+K[:2,2];dr.ellipse([cp[0]-4,cp[1]-4,cp[0]+4,cp[1]+4],outline='yellow',width=2)
    dr.text((12,12),'Frozen frame_v1 XYZ mm: '+', '.join(f'{v:.1f}' for v in xyz),fill='yellow');im.save(folder/'top_center_marked.png')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
