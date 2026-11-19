#!/usr/bin/env python3
"""New single-anchor camera frame: exact140/40/29 and parallel support XY.

No cached FK, servo I/O, nonrigid warp or old origin reuse. Forward direction
is an explicit inherited camera-frame convention, not an independent survey.
"""
import argparse,hashlib,json,math,re
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from audit_depth_tabletop_readonly import fit_support
from red_cube_geometry import top_rectangle
from build_fixed_corner_cloud_viewer import HTML


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True)
    f=parser.parse_args().capture
    if (f/'frame_v1.json').exists():raise ValueError('frame already frozen; do not overwrite')
    with np.load(f/'frame.npz') as z:pts=z['points'].copy();K=z['K'].copy();rgb=z['rgb'].copy()
    finite=np.isfinite(pts).all(axis=1)&(pts[:,2]>.06)&(pts[:,2]<.8);pts=pts[finite]
    uv=np.rint(pts[:,:2]/pts[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    visible=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0])
    pts=pts[visible];uv=uv[visible];colors=rgb[uv[:,1],uv[:,0]]
    c=colors.astype(float);red=(c[:,0]>90)&(c[:,0]>1.35*c[:,1])&(c[:,0]>1.35*c[:,2])&(c[:,0]-c[:,1]>25)
    n,d,rms,fraction=fit_support(pts[~red],iterations=200)
    # fit_support n points away from camera (d<0). Frame +Z faces camera.
    up=-np.asarray(n,dtype=float);normal_length=np.linalg.norm(up);up/=normal_length;d_up=-float(d)/normal_length
    heights=(pts@up+d_up)*1000
    if np.count_nonzero(red)<100:raise ValueError('insufficient red returns')
    top=red&(heights>=24)&(heights<=34)
    geometry=top_rectangle(pts[top],up)
    if not geometry['geometry_checks_passed']:raise ValueError('top rectangle rejected: '+str(geometry['rejection_reasons']))
    center=np.array(geometry['center_top_camera_m'])
    convention_path=Path('/ws/docs/真机/tmp/data/aurora_frozen_grid_recheck_20261022_140926/viewer_manifest.json')
    convention=json.loads(convention_path.read_text())
    forward_ref=np.array(convention['camera_to_frozen_axes_rotation'][0])
    forward=forward_ref-up*(up@forward_ref);forward/=np.linalg.norm(forward)
    left=np.cross(up,forward);left/=np.linalg.norm(left)
    A=np.vstack((forward,left,up));wanted=np.array([140.,40.,29.])
    b=wanted/1000-A@center
    origin_camera=-A.T@b
    points=(pts@A.T+b)*1000
    table_z=float((b[2]-d_up)*1000)
    measured_height=float((up@center+d_up)*1000)
    toppts=points[top];mean=toppts.mean(0);_,s,V=np.linalg.svd(toppts-mean,full_matrices=False)
    tn=V[-1];tn=tn if tn[2]>0 else -tn
    np.testing.assert_allclose(A@A.T,np.eye(3),atol=1e-12)
    np.testing.assert_allclose(np.linalg.det(A),1,atol=1e-12)
    np.testing.assert_allclose(A@up,[0,0,1],atol=1e-12)
    np.testing.assert_allclose((A@center+b)*1000,wanted,atol=1e-10)
    np.testing.assert_allclose(table_z+measured_height,29,atol=1e-10)
    np.testing.assert_allclose(np.linalg.norm(points[0]-points[-1]),np.linalg.norm(pts[0]-pts[-1])*1000,atol=1e-9)
    capture=json.loads((f/'capture.json').read_text())
    meta={'schema':'single-anchor-parallel-table-frame-v1','capture':str(f),'frame_status':'frozen_new_session_single_snapshot_not_independently_validated',
        'boot_id':capture['boot_id'],'user_anchor_top_xyz_mm':wanted.tolist(),
        'center_top_camera_m':center.tolist(),'rotation_camera_to_user':A.tolist(),
        'translation_camera_to_user_m':b.tolist(),'origin_camera_m':origin_camera.tolist(),
        'point_transform':'p_user_mm=1000*(rotation_camera_to_user*p_camera_m+translation_camera_to_user_m)',
        'axis_directions':'X forward convention projected to current table; Y left; Z away from table toward camera',
        'forward_reference_camera_vector':forward_ref.tolist(),'forward_source':str(convention_path),
        'forward_is_convention_not_independent_physical_survey':True,
        'previous_origin_reused':False,'current_cached_fk_used':False,
        'user_initial_pose_statement':'User confirms present actual physical pose is true initial; do not enforce oldID1=300 convention.',
        'cached_target_record_only':capture['cache_id6_to_id1'],'cache_is_hardware_measurement':False,
        'support_plane_camera_normal_up':up.tolist(),'support_plane_camera_d_up_m':float(d_up),
        'table_user_Z_mm':table_z,'table_parallel_XY':True,'table_Z_forced_zero':False,
        'measured_top_to_support_height_mm':measured_height,'top_center_user_mm':wanted.tolist(),
        'table_fit_rms_mm':rms*1000,'table_inlier_fraction':fraction,
        'top_geometry':geometry,'top_fit_normal_user':tn.tolist(),
        'top_tilt_to_support_deg':float(np.degrees(np.arccos(np.clip(tn[2],-1,1)))),
        'top_fit_rms_mm':float(s[-1]/np.sqrt(len(toppts))),
        'top_points':int(top.sum()),'source_points':len(points),
        'single_anchor_is_not_independent_accuracy_test':True,'multi_window_stability_verified':False,
        'physical_origin_and_yaw_verified':False,'scale_adjusted':False,'points_flattened':False,
        'production_calibration_changed':False,'servo_command_sent':False,'hardware_queries':0,
        'six_rigid_transform_checks_passed':True,
        'sources':[{'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in (f/'frame.npz',f/'capture.json',convention_path)]}
    (f/'frame_v1.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
    np.savez_compressed(f/'points_user_frame.npz',points_mm=points,rgb=colors,rotation=A,translation_m=b)
    np.savetxt(f/'points_user_frame_mm.csv',np.column_stack((points,colors)),delimiter=',',header='X_forward_mm,Y_left_mm,Z_up_mm,R,G,B',comments='',fmt=['%.3f']*3+['%d']*3)
    indices=np.flatnonzero(((uv[:,0]%3==0)&(uv[:,1]%3==0))|red)
    data={'newframe':np.round(points[indices],3).tolist(),'colors':colors[indices].tolist()}
    html=HTML.replace('<title>固定点点云对照（仅显示）</title>','<title>新初始位姿坐标 · 140/40/29</title>')
    html=html.replace('固定点点云 · 毫米刻度 · 仅对照，不改机器人','本次新建坐标 · 顶面中心[140,40,29]mm · 坐标已冻结')
    html=html.replace('O的XY为旧拟合先验，Z未实测。桌面轴为诊断，不是已标定固定点。深度缺失处不补点、不画假木块。',f'XY与本次桌面平行。桌面Z={table_z:+.2f}mm，非强制0；仅刚体变换、不改变尺度、不修改机器人标定。')
    html=html.replace('<option value="sdk">SDK轴 / 固定点XY先验 / Z假设0</option><option value="table">桌面诊断轴 / O′为拟合平面交点</option>','<option value="newframe">新单点＋桌面坐标 / mm</option>')
    html=html.replace("text([0,0,0],$('mode').value==='sdk'?'O? Z assumed':'O′ virtual plane origin','#ffd166')", "text([0,0,0],'O new frame','#ffd166');let q=coords([140,40,29]),p=project(q);ctx.strokeStyle='yellow';ctx.lineWidth=2;ctx.beginPath();ctx.arc(p[0],p[1],6,0,2*Math.PI);ctx.stroke();text(q,'TOP [140,40,29] mm','yellow')")
    details=f'<details><summary>坐标定义与冻结证据</summary><p>本次用户指定顶面中心140/40/29mm用于建系，不是独立精度验收。新点仅用固定相机→用户变换，不重调轴或锚点。X方向沿用既定相机前向投影，不用当前缓存FK；真实前向/固定点重合仍需独立多点验证。</p><p>测量顶面距拟合桌面{measured_height:.3f}mm。因此精确指定顶面Z29后，桌面Z为{table_z:+.3f}mm，仍与XY平行。未通过压缩/拉伸强制桌面Z0和顶面Z29同时满足。</p><a href="rgb.png">同步RGB</a> | <a href="newframe_3d.png">3D预览</a> | <a href="newframe_top.png">俯视</a> | <a href="newframe_side.png">侧视</a> | <a href="points_user_frame_mm.csv">全点CSV</a> | <a href="frame_v1.json">冻结变换</a><pre id="meta"></pre></details>'
    html=re.sub(r'<details>.*?</details>',details,html,count=1,flags=re.S)
    html=html.replace('__DATA__',json.dumps(data,separators=(',',':'))).replace('__META__',json.dumps(meta,ensure_ascii=False)).replace('__NS__',str(f))
    (f/'pointcloud_3d_newframe.html').write_text(html)
    corners=(np.array(geometry['corners_top_camera_m'])@A.T+b)*1000
    for name,az,el in [('3d',-.55,.75),('top',0,math.pi/2),('side',0,0)]:
        image=Image.new('RGB',(1400,1000),'#131d2b');draw=ImageDraw.Draw(image);scale=2.65
        def project(q):
            x,y,z=np.asarray(q)-[145.,-10.,0.];u=x*math.cos(az)-y*math.sin(az);v=x*math.sin(az)+y*math.cos(az)
            return (700+u*scale,560-(v*math.sin(el)+z*math.cos(el))*scale)
        def line(a,b,color,width=1):draw.line([project(a),project(b)],fill=color,width=width)
        for value in range(-180,341,20):
            if value>=-40:
                line([value,-180,0],[value,180,0],'#32445a');draw.text(project([value,-190,0]),str(value),fill='#bac8d8')
            if value<=180:
                line([-40,value,0],[340,value,0],'#32445a');draw.text(project([-54,value,0]),str(value),fill='#bac8d8')
        for i in indices:
            x,y=project(points[i])
            if 15<x<1385 and 110<y<975:draw.point((x,y),fill=tuple(map(int,colors[i])))
        for end,color,label in [([100,0,0],'#ff7777','+X forward'),([0,100,0],'#77ff99','+Y left'),([0,0,100],'#77bbff','+Z up')]:
            line([0,0,0],end,color,3);draw.text(project(end),label,fill=color)
            for tick in range(20,101,20):draw.text(project(np.array(end)*tick/100),str(tick),fill=color)
        for i in range(4):line(corners[i],corners[(i+1)%4],'cyan',2)
        cx,cy=project(wanted);draw.ellipse([cx-6,cy-6,cx+6,cy+6],outline='yellow',width=2);draw.text((cx-85,cy-24),'Top center [140,40,29] mm',fill='yellow')
        draw.text((25,15),'NEW SESSION / SINGLE ANCHOR FRAME / mm / NO ROBOT MOTION',fill='white')
        draw.text((25,40),f'Table parallel to XY at Z={table_z:+.2f}mm; observed local height={measured_height:.2f}mm.',fill='#ffd166')
        draw.text((25,65),'Rigid transform only; forward yaw inherited by convention; not independent calibration validation.',fill='#ffd166')
        image.save(f/f'newframe_{name}.png')
    print(json.dumps({k:v for k,v in meta.items() if k not in ('sources','top_geometry')},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
