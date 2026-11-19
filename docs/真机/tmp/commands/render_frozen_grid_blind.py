#!/usr/bin/env python3
"""Render blind capture in frozen camera->user coordinates; no new fitting."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import numpy as np
from PIL import Image,ImageDraw
from audit_aurora_hardware_fk_sensitivity import archived_matrix
from build_fixed_corner_cloud_viewer import HTML
import yaml


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True)
    f=parser.parse_args().capture
    anchor=Path('/ws/docs/真机/tmp/data/aurora_cloud_fixed_corner_20261022_105757')
    frozen_path=anchor/'display_leveled_transform.json'
    report_path=f/'position_result.json'
    if not report_path.exists():report_path=f/'provisional_coordinates.json'
    report=json.loads(report_path.read_text())
    repeat=report.get('schema')=='frozen-coordinate-repeat-measurement-v1'
    center_key='top_center_xyz_mm' if repeat else 'top_center_frozen_xyz_mm'
    geometry_key='top_geometry' if repeat else 'rectangle_diagnostic'
    center_label=', '.join(f'{v:.1f}' for v in report[center_key])
    plane_angle=report['support_tilt_to_frozen_Z_deg'] if repeat else report['frozen_plane_angle_gap_deg']
    assert hashlib.sha256(frozen_path.read_bytes()).hexdigest()==report['frozen_transform_sha256']
    frozen=json.loads(frozen_path.read_text());old=json.loads((anchor/'capture.json').read_text())
    camera=Path('/ws/docs/真机/received/camera_info.yaml')
    expected=json.loads((anchor/'visualization.json').read_text())['source_hashes'][str(camera)]
    assert hashlib.sha256(camera.read_bytes()).hexdigest()==expected
    T=archived_matrix(old['cached_fk_xyz_wxyz'])@np.array(yaml.safe_load(camera.read_text())['hand2cam_tf_matrix'])
    R=np.array(frozen['rotation_base_components_to_display']);origin=np.array(frozen['origin_base_model_m'])
    A=R@T[:3,:3];b=R@(T[:3,3]-origin)
    with np.load(f/'frame.npz') as z:pts=z['points'].copy();rgb=z['rgb'].copy();K=z['K'].copy()
    valid=np.isfinite(pts).all(axis=1)&(pts[:,2]>.06)&(pts[:,2]<.8);pts=pts[valid]
    uv=np.rint(pts[:,:2]/pts[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0]);pts=pts[good];uv=uv[good]
    colors=rgb[uv[:,1],uv[:,0]];points=(pts@A.T+b)*1000
    red=(colors[:,0]>90)&(colors[:,0]>1.35*colors[:,1])&(colors[:,0]>1.35*colors[:,2])&(colors[:,0].astype(float)-colors[:,1]>25)
    indices=np.flatnonzero(((uv[:,0]%3==0)&(uv[:,1]%3==0))|red)
    center=np.array(report[center_key])
    topcam=np.array(report[geometry_key]['center_top_camera_m'])
    np.testing.assert_allclose((A@topcam+b)*1000,center,atol=1e-10)
    np.testing.assert_allclose(A@A.T,np.eye(3),atol=1e-8)
    corners=np.array(report[geometry_key]['corners_top_camera_m'])
    corners=(corners@A.T+b)*1000
    meta={'schema':'blind-cloud-frozen-frame-viewer-v1','capture':str(f),
        'frozen_transform_source':str(frozen_path),'frozen_transform_sha256':report['frozen_transform_sha256'],
        'camera_to_frozen_axes_rotation':A.tolist(),'camera_to_frozen_axes_translation_m':b.tolist(),
        'center_xyz_mm':center.tolist(),'source_point_count':len(points),'display_point_count':len(indices),
        'new_plane_alignment_applied':False,'new_origin_alignment_applied':False,
        'current_cached_fk_used':False,'physical_camera_fixed_verified':False,
        'coordinates_provisional':True,'frozen_plane_gate_passed':False,
        'plane_angle_difference_deg':plane_angle,
        'plane_offset_difference_mm':report.get('frozen_plane_d_gap_mm'),
        'current_table_z_at_object_xy_mm':report.get('current_table_z_at_object_xy_mm'),
        'local_top_height_mm':report.get('top_height_perpendicular_to_current_table_mm'),
        'source_position_report':str(report_path),
        'robot_contacted':False,'calibration_changed':False,'servo_command_sent':False}
    data={'frozen':np.round(points[indices],3).tolist(),'colors':colors[indices].tolist()}
    h=HTML
    h=h.replace('<title>固定点点云对照（仅显示）</title>','<title>新位置点云 · 冻结坐标系</title>')
    h=h.replace('固定点点云 · 毫米刻度 · 仅对照，不改机器人','新位置3D点云 · 冻结旧坐标系 · 单位mm')
    h=h.replace('O的XY为旧拟合先验，Z未实测。桌面轴为诊断，不是已标定固定点。深度缺失处不补点、不画假木块。',
        f'原点和轴未重调。红顶面中心 [{center_label}] mm（暂定）。本次桌面与冻结平面不一致，未用新平面修正。')
    h=h.replace('<option value="sdk">SDK轴 / 固定点XY先验 / Z假设0</option><option value="table">桌面诊断轴 / O′为拟合平面交点</option>',
        '<option value="frozen">上次固定的桌面坐标系（不随本次平面改变）</option>')
    h=h.replace('let az=-.9,el=.7,scale=2,panX=0,panY=0','let az=-.55,el=.75,scale=2.3,panX=-220,panY=0')
    h=h.replace("panX=panY=0;scale=2;az=-.9;el=.7;","panX=-220;panY=0;scale=2.3;az=-.55;el=.75;")
    h=h.replace("text([0,0,0],$('mode').value==='sdk'?'O? Z assumed':'O′ virtual plane origin','#ffd166')",
        "text([0,0,0],'O frozen','#ffd166');let marker=project(coords(M.center_xyz_mm));ctx.strokeStyle='#ffff00';ctx.lineWidth=2;ctx.beginPath();ctx.arc(marker[0],marker[1],6,0,2*Math.PI);ctx.stroke();text(coords(M.center_xyz_mm),'TOP ["+center_label+"] mm (provisional)','#ffff00')")
    details='<details><summary>本次数据和坐标说明</summary><p>红X向前，绿Y向左，蓝Z为旧拟合桌面法向；单位mm。黄圈是本次顶面矩形中心。当前点云没有重新拟合坐标轴或平移原点，因此当前桌面不一定与Z=0完全重合。</p><p>设备已重新开机，实际相机位姿未独立确认。本次桌面与冻结平面偏角约1.24°、平面d差约−2.61mm；平面一致性门控未通过。Z34.2是冻结坐标读数，不是已验证木块高度。没有填补缺失深度。</p><a href="rgb.png">同步RGB</a> | <a href="blind_3d.png">3D静态图</a> | <a href="blind_top.png">俯视图</a> | <a href="blind_side.png">侧视图</a> | <a href="points_frozen_frame_mm.csv">全点毫米坐标CSV</a><pre id="meta"></pre></details>'
    details=details.replace('偏角约1.24°、平面d差约−2.61mm',f'偏角约{plane_angle:.2f}°').replace('Z34.2',f'Z{center[2]:.1f}')
    if repeat:
        details=details.replace('没有填补缺失深度。',f"顶面距本次拟合桌面约{report['top_height_perpendicular_to_current_table_mm']:.2f}mm；这个局部高度不替换冻结坐标Z。没有填补缺失深度。")
    h=re.sub(r'<details>.*?</details>',details,h,count=1,flags=re.S)
    h=h.replace('__DATA__',json.dumps(data,separators=(',',':'))).replace('__META__',json.dumps(meta,ensure_ascii=False)).replace('__NS__',str(f))
    (f/'pointcloud_3d_frozen.html').write_text(h)
    np.savez_compressed(f/'points_frozen_frame.npz',points_mm=points,rgb=colors,rotation=A,translation_m=b)
    np.savetxt(f/'points_frozen_frame_mm.csv',np.column_stack((points,colors)),delimiter=',',header='X_forward_mm,Y_left_mm,Z_frozen_mm,R,G,B',comments='',fmt=['%.3f']*3+['%d']*3)
    # Draw static previews with identical metric scale on all 3 axes.
    for name,az,el in [('3d',-.55,.75),('top',0,math.pi/2),('side',0,0)]:
        im=Image.new('RGB',(1400,1000),'#131d2b');dr=ImageDraw.Draw(im);scale=2.65
        def project(q):
            x,y,z=np.asarray(q)-[145.,-10.,0.]
            u=x*math.cos(az)-y*math.sin(az);v=x*math.sin(az)+y*math.cos(az)
            return (700+u*scale,560-(v*math.sin(el)+z*math.cos(el))*scale)
        def line(a,b,color,width=1):dr.line([project(a),project(b)],fill=color,width=width)
        for v in range(-180,341,20):
            if v>=-40:
                line([v,-180,0],[v,180,0],'#32445a');dr.text(project([v,-190,0]),str(v),fill='#bac8d8')
            if v<=180:
                line([-40,v,0],[340,v,0],'#32445a');dr.text(project([-54,v,0]),str(v),fill='#bac8d8')
        # Painter ordering by view depth rather than source array order.
        selected=points[indices]-[145.,-10.,0.]
        depth=(selected[:,0]*math.sin(az)+selected[:,1]*math.cos(az))*math.cos(el)-selected[:,2]*math.sin(el)
        for i in indices[np.argsort(-depth)]:
            x,y=project(points[i])
            if 15<x<1385 and 110<y<975:dr.point((x,y),fill=tuple(map(int,colors[i])))
        for end,col,label in [([100,0,0],'#ff7777','+X forward'),([0,100,0],'#77ff99','+Y left'),([0,0,100],'#77bbff','+Z frozen')]:
            line([0,0,0],end,col,3);dr.text(project(end),label,fill=col)
            for v in range(20,101,20):dr.text(project(np.asarray(end)*v/100),str(v),fill=col)
        for i in range(4):line(corners[i],corners[(i+1)%4],'cyan',2)
        x,y=project(center);dr.ellipse([x-6,y-6,x+6,y+6],outline='yellow',width=2)
        dr.text((x-130,y-27),f'Top center [{center_label}] mm',fill='yellow')
        dr.text((25,16),'NEW PLACEMENT / FROZEN PREVIOUS FRAME / millimeters',fill='white')
        dr.text((25,40),'PROVISIONAL: camera pose after reboot unverified; support plane screen failed.',fill='#ffd166')
        dr.text((25,64),'No new origin/axis/plane correction. XYZ are not certified physical coordinates.',fill='#ffd166')
        im.save(f/f'blind_{name}.png')
    (f/'viewer_manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(meta,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
