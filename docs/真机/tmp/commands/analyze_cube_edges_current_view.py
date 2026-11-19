#!/usr/bin/env python3
"""Pure-NumPy cube edge direction analysis from latest D435i view.

Avoids cv2/NumPy ABI issue. Fits support plane from aligned depth ROI,
projects RGB mask min-area rectangle corners to a 30 mm top plane, then
transforms edge directions to base. Read-only.
"""
import glob,json,math
from pathlib import Path
import numpy as np
ROOT=Path(sorted(glob.glob('/ws/docs/真机/tmp/data/d435i_cube_edge_confirmed_view_*'),key=lambda p:Path(p).stat().st_mtime)[-1])
z=np.load(ROOT/'synchronized_frame.npz');rgb=z['rgb'];depth=z['depth_m'];mask=z['red_mask'];report=json.load(open(ROOT/'report.json'));K=np.array(report['camera_info']['rgb_info']['K'],float).reshape(3,3);H,W=mask.shape
# Use first-frame depth and support ROI. Plane equation n dot p + d = 0.
yy,xx=np.indices(depth.shape);valid=np.isfinite(depth)&(depth>0);roi=valid&(xx>=100)&(xx<=350)&(yy>=300)&(yy<=430);P=np.c_[(xx[roi]-K[0,2])*depth[roi]/K[0,0],(yy[roi]-K[1,2])*depth[roi]/K[1,1],depth[roi]];c=P.mean(0);_,_,vh=np.linalg.svd(P-c,full_matrices=False);n=vh[-1];n/=np.linalg.norm(n);d=-n@c
if n[2]>0:n=-n;d=-d
# Exact RGB mask boundary and convex hull via monotonic chain.
y,x=np.where(mask);pts=np.unique(np.c_[x.astype(float),y.astype(float)],axis=0);pts=sorted(map(tuple,pts))
def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
lo=[]
for q in pts:
 while len(lo)>=2 and cross(lo[-2],lo[-1],q)<=0:lo.pop()
 lo.append(q)
up=[]
for q in reversed(pts):
 while len(up)>=2 and cross(up[-2],up[-1],q)<=0:up.pop()
 up.append(q)
hull=np.array(lo[:-1]+up[:-1],float);center=hull.mean(0);qh=hull-center
# rotating calipers brute force over hull edge angles
best=None
for i in range(len(hull)):
 edge=hull[(i+1)%len(hull)]-hull[i];ang=math.atan2(edge[1],edge[0]);u=np.array([math.cos(ang),math.sin(ang)]);v=np.array([-u[1],u[0]]);pu=qh@u;pv=qh@v;area=np.ptp(pu)*np.ptp(pv)
 if best is None or area<best[0]:best=(area,ang,u,v,pu.min(),pu.max(),pv.min(),pv.max())
_,ang,u,v,umin,umax,vmin,vmax=best
corners=np.array([center+umin*u+vmin*v,center+umax*u+vmin*v,center+umax*u+vmax*v,center+umin*u+vmax*v])
# Intersect undistorted RGB ray with top plane offset 30mm along support normal toward camera/object side.
# Support plane normal sign chosen arbitrary; derive top plane using point on support + 30mm opposite camera-facing normal.
# Camera lies near origin; choose normal orientation so top plane is farther along signed coordinate by 30mm.
# Use support plane and evaluate both +/- 0.030 offsets; select one with positive ray intersections and z near red depth.
ray=lambda p: np.array([(p[0]-K[0,2])/K[0,0],(p[1]-K[1,2])/K[1,1],1.0])
base_info='/ws/docs/真机/tmp/data/d435i_handeye_local_20261017_142445/solve_combined_12/d435i_camera_info_candidate_v2.yaml'
import yaml
T=np.array(yaml.safe_load(open(base_info))['hand2cam_tf_matrix'],float);qw,qx,qy,qz=.8763066800438637,0,.4817536741017153,0;E=np.eye(4);E[:3,:3]=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],[2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],[2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]]);BR=E[:3,:3]@T[:3,:3]
# Choose plane offset in both directions, report candidates.
def intersect_plane(offset):
 # plane n.p + d_offset = 0; moving from support by offset along n
 dd=d-offset
 out=[]
 for p in corners:
  r=ray(p);lam=-dd/(n@r);out.append(r*lam)
 return np.array(out)
opts=[]
for off in [-.030,.030]:
 Q=intersect_plane(off);B=(E[:3,:3]@T[:3,:3]@Q.T).T;edge=B[1]-B[0];edge/=np.linalg.norm(edge);opts.append((off,Q,B,edge))
# select positive z top points and closest median z to reported red depth median
red_depth=depth[mask&valid];med=float(np.median(red_depth)) if len(red_depth) else .19
chosen=min(opts,key=lambda x:abs(float(np.median(x[1][:,2]))-med))
off,Q,B,e=chosen;e2=np.array([-e[1],e[0],0.0]);e2/=np.linalg.norm(e2)
print('ROOT',ROOT);print('hull',len(hull),'rect_angle_img_deg',math.degrees(ang)%180,'rect_size_px',np.ptp(qh@u),np.ptp(qh@v));print('support_plane',n,d,'top_offset',off,'top_z',Q[:,2]);print('base_edge1',e,'deg',math.degrees(math.atan2(e[1],e[0]))%180);print('base_edge2',e2,'deg',math.degrees(math.atan2(e2[1],e2[0]))%180);print('corners_px',corners.tolist());print('base_corners',B.tolist())
out={'schema':'d435i-cube-edge-current-view-v1','source':str(ROOT),'rgb_mask_pixels':int(mask.sum()),'support_plane_camera_normal':n.tolist(),'support_plane_d':float(d),'top_plane_offset_m':off,'rectangle_angle_image_deg_mod180':math.degrees(ang)%180,'rectangle_size_px':[float(np.ptp(qh@u)),float(np.ptp(qh@v))],'corners_px':corners.tolist(),'corners_base_m':B.tolist(),'edge_groups_base_xy_deg_mod180':[math.degrees(math.atan2(e[1],e[0]))%180,math.degrees(math.atan2(e2[1],e2[0]))%180],'depth_red_median':med,'servo_command_sent':False}
Path('/ws/docs/真机/tmp/data/d435i_cube_edge_current_view.json').write_text(json.dumps(out,indent=2))
