#!/usr/bin/env python3
"""Render every valid observed depth point in explicitly frozen frame_v1.
Does not require a valid object pose; holes stay holes. No robot I/O.
"""
import argparse,hashlib,json,math,re
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from build_fixed_corner_cloud_viewer import HTML


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--capture',type=Path,required=True);ap.add_argument('--frame',type=Path,required=True)
    a=ap.parse_args();f=a.capture;fr=json.loads(a.frame.read_text());cap=json.loads((f/'capture.json').read_text())
    if cap['boot_id']!=fr['boot_id']:raise ValueError('different boot; review before frozen frame reuse')
    A=np.array(fr['rotation_camera_to_user']);b=np.array(fr['translation_camera_to_user_m'])
    with np.load(f/'frame.npz') as z:p=z['points'].copy();rgb=z['rgb'].copy();K=z['K'].copy();D=z['D'].copy()
    with np.load(Path(fr['capture'])/'frame.npz') as z:
        if not np.array_equal(K,z['K']) or not np.array_equal(D,z['D']):raise ValueError('intrinsics changed')
    valid=np.isfinite(p).all(axis=1)&(p[:,2]>.06)&(p[:,2]<.8);p=p[valid]
    uv=np.rint(p[:,:2]/p[:,2,None]*[K[0,0],K[1,1]]+K[:2,2]).astype(int)
    good=(uv[:,0]>=0)&(uv[:,0]<rgb.shape[1])&(uv[:,1]>=0)&(uv[:,1]<rgb.shape[0]);p=p[good];uv=uv[good]
    c=rgb[uv[:,1],uv[:,0]];cf=c.astype(float)
    red=(cf[:,0]>90)&(cf[:,0]>1.35*cf[:,1])&(cf[:,0]>1.35*cf[:,2])&(cf[:,0]-cf[:,1]>25)
    points=(p@A.T+b)*1000
    np.testing.assert_allclose(A@A.T,np.eye(3),atol=1e-10)
    # Full valid cloud in viewer; no surface inference and no object-center marker.
    data={'frozen':np.round(points,3).tolist(),'colors':c.tolist()}
    result={'schema':'framev1-raw-cloud-viewer-v1','capture':str(f),'frozen_frame':str(a.frame),
        'frozen_frame_sha256':hashlib.sha256(a.frame.read_bytes()).hexdigest(),
        'source_frame_sha256':hashlib.sha256((f/'frame.npz').read_bytes()).hexdigest(),
        'source_points':cap['point_count'],'display_points':len(points),'red_depth_return_count':int(red.sum()),
        'coordinate_transform_refitted':False,'object_top_center_available':False,
        'hole_filling':False,'all_valid_points_in_interactive_viewer':True,
        'current_cached_fk_used':False,'production_calibration_changed':False,'servo_command_sent':False}
    warning=f"原始有效点全部显示；木块红区域深度返回{int(red.sum())}点，顶面中心无有效测量。空洞未填补；坐标轴沿用冻结frame_v1。"
    h=HTML.replace('<title>固定点点云对照（仅显示）</title>','<title>原始点云 · 冻结frame_v1 · 不补空洞</title>')
    h=h.replace('固定点点云 · 毫米刻度 · 仅对照，不改机器人','当前原始点云 · frame_v1毫米坐标 · 深度空洞保留')
    h=h.replace('O的XY为旧拟合先验，Z未实测。桌面轴为诊断，不是已标定固定点。深度缺失处不补点、不画假木块。',warning)
    h=h.replace('<option value="sdk">SDK轴 / 固定点XY先验 / Z假设0</option><option value="table">桌面诊断轴 / O′为拟合平面交点</option>','<option value="frozen">本次冻结frame_v1 / mm</option>')
    h=h.replace("$('mode').value==='sdk'?'O? Z assumed':'O′ virtual plane origin'","'O frame_v1'")
    details='<details><summary>说明与原始数据</summary><p>X向前、Y向左、Z向上。初始锚点140/40/29mm参与建系，不是新位置真值。没有用本帧桌面重新调轴或原点。红色深度稀疏不能通过画一个虚拟木块替代；RGB可见不等于深度可测。着色为registered点投影，边缘可能串色。</p><a href="rgb.png">同步RGB</a> | <a href="raw_3d.png">3D预览</a> | <a href="raw_top.png">俯视</a> | <a href="raw_side.png">侧视</a> | <a href="points_framev1_mm.csv">全点CSV</a><pre id="meta"></pre></details>'
    h=re.sub(r'<details>.*?</details>',details,h,count=1,flags=re.S)
    h=h.replace('__DATA__',json.dumps(data,separators=(',',':'))).replace('__META__',json.dumps(result,ensure_ascii=False)).replace('__NS__',str(f))
    (f/'pointcloud_3d_framev1.html').write_text(h)
    np.savez_compressed(f/'points_framev1.npz',points_mm=points,rgb=c,rotation=A,translation_m=b)
    np.savetxt(f/'points_framev1_mm.csv',np.column_stack((points,c)),delimiter=',',header='X_forward_mm,Y_left_mm,Z_up_mm,R,G,B',comments='',fmt=['%.3f']*3+['%d']*3)
    for view,az,el in [('3d',-.55,.75),('top',0,math.pi/2),('side',0,0)]:
        im=Image.new('RGB',(1400,1000),'#131d2b');draw=ImageDraw.Draw(im);scale=2.65
        def project(q):
            x,y,z=np.asarray(q)-[145.,-10.,0.];u=x*math.cos(az)-y*math.sin(az);v=x*math.sin(az)+y*math.cos(az)
            return (700+u*scale,560-(v*math.sin(el)+z*math.cos(el))*scale)
        def line(a,b,color,width=1):draw.line([project(a),project(b)],fill=color,width=width)
        for val in range(-180,341,20):
            if val>=-40:
                line([val,-180,0],[val,180,0],'#32445a');draw.text(project([val,-190,0]),str(val),fill='#bac8d8')
            if val<=180:
                line([-40,val,0],[340,val,0],'#32445a');draw.text(project([-54,val,0]),str(val),fill='#bac8d8')
        selected=points-[145.,-10.,0.];depth=(selected[:,0]*math.sin(az)+selected[:,1]*math.cos(az))*math.cos(el)-selected[:,2]*math.sin(el)
        for i in np.argsort(-depth):
            x,y=project(points[i])
            if 15<x<1385 and 110<y<975:draw.point((x,y),fill=tuple(map(int,c[i])))
        for end,color,label in [([100,0,0],'#ff7777','+X forward'),([0,100,0],'#77ff99','+Y left'),([0,0,100],'#77bbff','+Z up')]:
            line([0,0,0],end,color,3);draw.text(project(end),label,fill=color)
            for tick in range(20,101,20):draw.text(project(np.asarray(end)*tick/100),str(tick),fill=color)
        draw.text((25,16),'RAW OBSERVED CLOUD / FROZEN FRAME_V1 / millimeters',fill='white')
        draw.text((25,40),f'{len(points)} observed points; red-depth returns {int(red.sum())}; NO inferred object center or filled cube.',fill='#ffd166')
        draw.text((25,64),'All valid observed points drawn. Coordinate axes unchanged. Missing depth remains missing.',fill='#ffd166')
        im.save(f/f'raw_{view}.png')
    (f/'viewer_manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
