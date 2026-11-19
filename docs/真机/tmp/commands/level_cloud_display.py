#!/usr/bin/env python3
"""Level display axes to measured support; preserve user140/40 top center.

Rigid display transform only. No serial/ROS, calibration or point warping.
"""
import argparse,hashlib,json,math,re
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True)
    f=parser.parse_args().capture
    meta=json.loads((f/'visualization.json').read_text())
    top=json.loads((f/'red_top_center.json').read_text())
    with np.load(f/'coordinate_layers.npz') as z:
        base=z['base_model_points_m'];colors=z['rgb'];camera=z['camera_points_m']
    n=np.array(meta['table_layer']['normal_base'],float)
    length=np.linalg.norm(n);n/=length;d=meta['table_layer']['plane_d_base_m']/length
    x=np.array([1.,0,0]);x-=n*(n@x);x/=np.linalg.norm(x)
    y=np.cross(n,x);B=np.column_stack((x,y,n));R=B.T
    prior=np.array(meta['table_layer']['origin_base_m'],float)
    prior-=n*(prior@n+d)
    cbase=np.array(top['center_sdk_corner_mm'])/1000+np.array(meta['sdk_layer']['origin_base_m'])
    center_old=(cbase-prior)@B*1000
    shift=np.array([center_old[0]-140,center_old[1]-40,0.])
    origin=prior+B@(shift/1000)
    p=(base-origin)@B*1000
    center=(cbase-origin)@B*1000
    red=(colors[:,0]>90)&(colors[:,0]>1.35*colors[:,1])&(colors[:,0]>1.35*colors[:,2])&(colors[:,0].astype(float)-colors[:,1]>25)
    band=red&(p[:,2]>=24)&(p[:,2]<=32)
    pts=p[band];centroid=pts.mean(axis=0)
    _,s,V=np.linalg.svd(pts-centroid,full_matrices=False)
    nt=V[-1];nt*=1 if nt[2]>=0 else -1
    top_tilt=float(np.degrees(np.arccos(np.clip(nt[2],-1,1))))
    # Coordinate components rotation convention: first Ry then Rx.
    ay=math.atan2(-n[0],n[2]);Ry=np.array([[math.cos(ay),0,math.sin(ay)],[0,1,0],[-math.sin(ay),0,math.cos(ay)]])
    nr=Ry@n;ax=math.atan2(nr[1],nr[2])
    rng=np.random.default_rng(42)
    indices=np.arange(len(p)) if len(p)<25000 else np.sort(np.unique(np.r_[rng.choice(len(p),22000,replace=False),np.flatnonzero(red)]))
    points=np.round(p[indices],3).tolist()
    data={'sdk':points,'table':points,'colors':colors[indices].tolist()}
    report={'schema':'user-cloud-display-leveled-v1','source_capture':str(f),
        'display_transform':'p_display_mm=1000*R*(p_base_model_m-origin_base_model_m)',
        'rotation_base_components_to_display':R.tolist(),'origin_base_model_m':origin.tolist(),
        'basis_display_axes_in_base_columns':B.tolist(),
        'level_rotation_magnitude_deg':float(np.degrees(np.arccos(np.clip(n[2],-1,1)))),
        'alternative_leveling_components_Ry_then_Rx_deg':[math.degrees(ay),math.degrees(ax)],
        'alternative_components_differ_from_selected_basis_by_yaw':True,
        'display_top_center_mm':center.tolist(),'top_plane_normal_display':nt.tolist(),
        'top_plane_tilt_relative_support_deg':top_tilt,
        'top_fit_rms_mm':float(s[-1]/math.sqrt(len(pts))),
        'table_fit_rms_mm':meta['table_layer']['table_plane_rms_mm'],
        'table_display_Z_zero':True,'top_points_not_flattened':True,
        'physical_corner_origin_verified':False,'axis_calibration_verified':False,
        'user140_40_is_display_assignment_not_holdout':True,
        'original_cloud_preserved':True,'production_calibration_changed':False,
        'motion_sent':False,'viewer_point_count':len(indices),
        'source_hashes':{n:hashlib.sha256((f/n).read_bytes()).hexdigest() for n in ('frame.npz','visualization.json','red_top_center.json')}}
    # Transform validation: proper rigid rotation, plane mapped to Z0, point
    # distance preservation, and user anchor maintained exactly.
    np.testing.assert_allclose(R@R.T,np.eye(3),atol=1e-12)
    np.testing.assert_allclose(np.linalg.det(R),1,atol=1e-12)
    np.testing.assert_allclose(R@n,[0,0,1],atol=1e-12)
    np.testing.assert_allclose(origin@n+d,0,atol=1e-12)
    np.testing.assert_allclose(center[:2],[140,40],atol=1e-10)
    np.testing.assert_allclose(np.linalg.norm(p[0]-p[-1]),np.linalg.norm(base[0]-base[-1])*1000,atol=1e-9)
    report['six_transform_checks_passed']=True
    (f/'display_leveled_transform.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    np.savetxt(f/'points_display_leveled_mm.csv',np.column_stack((p,colors)),delimiter=',',
        header='display_forward_X_mm,display_left_Y_mm,above_fitted_support_Z_mm,R,G,B',comments='',fmt=['%.3f']*3+['%d']*3)
    np.savez_compressed(f/'display_leveled_points.npz',points_mm=p,rgb=colors,rotation_base_to_display=R,origin_base_m=origin)
    html=(f/'pointcloud_3d.html').read_text()
    html=re.sub(r'const D=.*?,M=.*?;document.getElementById',lambda _: 'const D='+json.dumps(data,separators=(',',':'))+',M='+json.dumps(report,ensure_ascii=False)+';document.getElementById',html,count=1)
    html=html.replace('<title>固定点点云对照（仅显示）</title>','<title>桌面摆平 · 红顶面中心140/40mm</title>')
    html=html.replace('固定点点云 · 毫米刻度 · 仅对照，不改机器人','桌面已摆平 · 红顶面中心140/40mm · 仅显示')
    html=html.replace('O的XY为旧拟合先验，Z未实测。桌面轴为诊断，不是已标定固定点。深度缺失处不补点、不画假木块。','桌面Z=0；顶面中心X=140、Y=40mm。只做刚体显示变换，未修机器人标定，顶面保留实际残余倾斜。')
    html=html.replace('<option value="sdk">SDK轴 / 固定点XY先验 / Z假设0</option><option value="table">桌面诊断轴 / O′为拟合平面交点</option>','<option value="table">桌面摆平 / 用户指定XY原点 / Z距拟合桌面</option>')
    html=html.replace("?'O? Z assumed':'O′ virtual plane origin'","?'O display':'O display / table Z=0'")
    html=re.sub(r'<details>.*?</details>', '<details><summary>本次坐标调整说明</summary><p>仅显示坐标系：Z轴取拟合桌面法向，X轴取原SDK前方在桌面投影，Y轴与两者正交。显示原点在拟合桌面上，使红顶面中心XY=140/40mm；不是独立测得的底座拐角。单点不能验证尺度或实际轴方向。</p><p>原始点云不改，不逐点压平木块。顶面相对桌面的残余拟合倾斜约'+f'{top_tilt:.2f}°。原二维中心补偿未套点云。坐标仅供对照，不用于动作。</p><a href="rgb.png">当前RGB</a> | <a href="leveled_3d.png">3D预览</a> | <a href="leveled_top.png">俯视</a> | <a href="points_display_leveled_mm.csv">当前显示坐标CSV</a><pre id="meta"></pre></details>',html,count=1,flags=re.S)
    (f/'pointcloud_3d_leveled.html').write_text(html)
    # Equal-scale orthographic 3D preview, frontal orientation keeps +X right.
    for view,az,el in [('3d',-.55,.75),('top',0,math.pi/2),('side',0,0)]:
        im=Image.new('RGB',(1400,1000),'#131d2b');dr=ImageDraw.Draw(im);scale=2.8
        def screen(q):
            x,y,z=np.asarray(q)-np.array([150.,0.,0.]);u=x*math.cos(az)-y*math.sin(az);v=x*math.sin(az)+y*math.cos(az)
            return (700+u*scale,560-(v*math.sin(el)+z*math.cos(el))*scale)
        def line(a,b,color,width=1):dr.line([screen(a),screen(b)],fill=color,width=width)
        for val in range(-160,341,20):
            if val>=-40:
                line([val,-160,0],[val,180,0],'#364960');dr.text(screen([val,-170,0]),str(val),fill='#b4c4d6')
            if val<=180:
                line([-40,val,0],[340,val,0],'#364960');dr.text(screen([-52,val,0]),str(val),fill='#b4c4d6')
        for idx in indices:
            xx,yy=screen(p[idx])
            if 15<xx<1385 and 95<yy<975:dr.point((xx,yy),fill=tuple(map(int,colors[idx])))
        for end,col,label in [([100,0,0],'#ff7777','+X forward'),([0,100,0],'#77ff99','+Y left'),([0,0,100],'#77bbff','+Z table normal')]:
            line([0,0,0],end,col,3);dr.text(screen(end),label,fill=col)
        cx,cy=screen(center);dr.ellipse([cx-6,cy-6,cx+6,cy+6],outline='yellow',width=2)
        dr.text((cx+10,cy-20),f'Top center [140.0, 40.0, {center[2]:.2f}] mm',fill='yellow')
        dr.text((25,15),'LEVELED DISPLAY / units mm / table XY plane is Z=0',fill='white')
        dr.text((25,38),'Rigid display transform only; user-assigned XY anchor; NOT robot calibration.',fill='#ffd166')
        dr.text((25,61),f'Top residual tilt to table {top_tilt:.2f} deg; no flattening or depth filling.',fill='#ffd166')
        im.save(f/f'leveled_{view}.png')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
