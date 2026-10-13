#!/usr/bin/env python3
"""Measure red-ROI depth coverage using two projection hypotheses.

same_pixel: valid depth at RGB mask pixels; meaningful only if SDK aligns depth.
device_extrinsic: depth pixels -> 3D depth -> device T_depth_rgb inverse -> RGB.
Read-only ROS sampler; no robot commands or parameter changes.
"""
import argparse
import json
import time

import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image

# Device-published transform: parent=depth_camera_link, child=rgb_camera_link.
# This is T_depth_rgb (RGB coordinates -> depth coordinates). Invert for depth -> RGB.
T_DEPTH_RGB = np.array([
    [0.99994782, 0.01021583, 0.00015616, -0.009983209893107414],
    [-0.01021649, 0.99993503, 0.00505204, 0.00020018400391563773],
    [-0.00010453, -0.00505338, 0.99998723, 0.000641933991573751],
    [0.0, 0.0, 0.0, 1.0],
])
T_RGB_DEPTH = np.linalg.inv(T_DEPTH_RGB)


def largest_component(mask):
    seen = np.zeros(mask.shape, bool); best = []; height, width = mask.shape
    for sy, sx in zip(*np.where(mask)):
        if seen[sy, sx]: continue
        stack = [(int(sy), int(sx))]; seen[sy, sx] = True; comp = []
        while stack:
            y, x = stack.pop(); comp.append((y, x))
            for dy, dx in ((1,0),(-1,0),(0,1),(0,-1)):
                ny, nx = y+dy, x+dx
                if 0 <= ny < height and 0 <= nx < width and mask[ny,nx] and not seen[ny,nx]:
                    seen[ny,nx] = True; stack.append((ny,nx))
        if len(comp) > len(best): best = comp
    out = np.zeros(mask.shape, bool)
    if best:
        yy, xx = zip(*best); out[np.asarray(yy), np.asarray(xx)] = True
    return out


def undistort_pixels(u, v, camera_info):
    fx, fy, cx, cy = camera_info.k[0], camera_info.k[4], camera_info.k[2], camera_info.k[5]
    xd, yd = (u-cx)/fx, (v-cy)/fy
    x, y = xd.copy(), yd.copy()
    k1, k2, p1, p2, k3 = camera_info.d[:5]
    for _ in range(6):
        r2 = x*x + y*y
        radial = 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
        dx = 2*p1*x*y + p2*(r2 + 2*x*x)
        dy = p1*(r2 + 2*y*y) + 2*p2*x*y
        x = (xd-dx)/radial; y = (yd-dy)/radial
    return x, y


def distort_project(points, camera_info):
    x, y = points[:,0]/points[:,2], points[:,1]/points[:,2]
    k1, k2, p1, p2, k3 = camera_info.d[:5]
    r2=x*x+y*y; radial=1+k1*r2+k2*r2*r2+k3*r2*r2*r2
    xd=x*radial+2*p1*x*y+p2*(r2+2*x*x)
    yd=y*radial+p1*(r2+2*y*y)+2*p2*x*y
    return (camera_info.k[0]*xd+camera_info.k[2],
            camera_info.k[4]*yd+camera_info.k[5])


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--label',default='sample')
    parser.add_argument('--frames',type=int,default=12); parser.add_argument('--timeout',type=float,default=40)
    args=parser.parse_args(); rclpy.init(); node=rclpy.create_node('red_depth_projection_sampler')
    msgs={}; arrivals={}; rows=[]; last=None
    def cb(key):
        def receive(msg): msgs[key]=msg; arrivals[key]=time.monotonic()
        return receive
    for key,typ,topic in [('rgb',Image,'/depth_cam/rgb/image_raw'),('depth',Image,'/depth_cam/depth/image_raw'),('rgb_ci',CameraInfo,'/depth_cam/rgb/camera_info'),('depth_ci',CameraInfo,'/depth_cam/depth/camera_info')]:
        node.create_subscription(typ,topic,cb(key),10)
    end=time.monotonic()+args.timeout
    try:
        while time.monotonic()<end and len(rows)<args.frames:
            rclpy.spin_once(node,timeout_sec=.1)
            if len(msgs)<4 or abs(arrivals['rgb']-arrivals['depth'])>.08: continue
            rgb,depth=msgs['rgb'],msgs['depth']; stamp=(rgb.header.stamp.sec,rgb.header.stamp.nanosec)
            if stamp==last: continue
            last=stamp
            image=np.ndarray((rgb.height,rgb.width,3),np.uint8,buffer=rgb.data,strides=(rgb.step,3,1)).astype(float)
            if rgb.encoding=='bgr8': image=image[:,:,::-1]
            red,green,blue=image[:,:,0],image[:,:,1],image[:,:,2]
            mask=largest_component((red>90)&(red>1.35*green)&(red>1.35*blue)&(red-green>25))
            if mask.sum()<100 or depth.encoding not in ('mono16','16UC1'): continue
            z=np.ndarray((depth.height,depth.width),dtype='>u2' if depth.is_bigendian else '<u2',buffer=depth.data,strides=(depth.step,2)).astype(float)*.001
            if z.shape!=mask.shape: raise RuntimeError('RGB/depth resolution mismatch')
            valid=z>0
            same=int((valid&mask).sum())
            vv,uu=np.where(valid); zz=z[vv,uu]
            xn,yn=undistort_pixels(uu.astype(float),vv.astype(float),msgs['depth_ci'])
            depth_points=np.column_stack((xn*zz,yn*zz,zz,np.ones(len(zz))))
            rgb_points=(T_RGB_DEPTH@depth_points.T).T[:,:3]
            front=rgb_points[:,2]>.01; rgb_points=rgb_points[front]
            pu,pv=distort_project(rgb_points,msgs['rgb_ci']); pu=np.rint(pu).astype(int);pv=np.rint(pv).astype(int)
            inside=(pu>=0)&(pu<rgb.width)&(pv>=0)&(pv<rgb.height);pu,pv=pu[inside],pv[inside]
            hit=mask[pv,pu]; unique=np.unique(np.column_stack((pu[hit],pv[hit])),axis=0)
            row={'frame':len(rows)+1,'red_pixels':int(mask.sum()),'same_pixel_valid':same,'same_pixel_fraction':float(same/mask.sum()),'device_tf_unique_pixels':int(len(unique)),'device_tf_fraction':float(len(unique)/mask.sum()),'receipt_gap_s':float(abs(arrivals['rgb']-arrivals['depth']))}
            rows.append(row);print(json.dumps(row),flush=True)
    finally: node.destroy_node();rclpy.shutdown()
    if len(rows)<args.frames: raise SystemExit(f'only {len(rows)}/{args.frames} frames')
    summary={'label':args.label,'frames':len(rows)}
    for key in ('same_pixel_fraction','device_tf_fraction'):
        a=np.array([r[key] for r in rows]);summary[key+'_mean']=float(a.mean());summary[key+'_std']=float(a.std())
    summary['servo_command_sent']=False;print('SUMMARY '+json.dumps(summary),flush=True)
if __name__=='__main__':main()
