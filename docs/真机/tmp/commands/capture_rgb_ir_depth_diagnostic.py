#!/usr/bin/env python3
"""Capture synchronized-ish RGB/IR/depth diagnostics from existing ROS topics.

Writes RGB, IR visualization, depth visualization, red-ROI validity overlay,
and JSON stats. No camera parameter changes and no robot commands.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import rclpy
from sensor_msgs.msg import Image as RosImage


def largest_component(mask):
    seen=np.zeros(mask.shape,bool);best=[];h,w=mask.shape
    for sy,sx in zip(*np.where(mask)):
        if seen[sy,sx]:continue
        stack=[(int(sy),int(sx))];seen[sy,sx]=True;comp=[]
        while stack:
            y,x=stack.pop();comp.append((y,x))
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                ny,nx=y+dy,x+dx
                if 0<=ny<h and 0<=nx<w and mask[ny,nx] and not seen[ny,nx]:
                    seen[ny,nx]=True;stack.append((ny,nx))
        if len(comp)>len(best):best=comp
    out=np.zeros(mask.shape,bool)
    if best:
        yy,xx=zip(*best);out[np.asarray(yy),np.asarray(xx)]=True
    return out


def mono_array(message):
    if message.encoding in ('mono8','8UC1'):
        return np.ndarray((message.height,message.width),np.uint8,buffer=message.data,strides=(message.step,1)).copy()
    if message.encoding in ('mono16','16UC1'):
        dtype='>u2' if message.is_bigendian else '<u2'
        return np.ndarray((message.height,message.width),dtype,buffer=message.data,strides=(message.step,2)).copy()
    if message.encoding=='32FC1':
        dtype='>f4' if message.is_bigendian else '<f4'
        return np.ndarray((message.height,message.width),dtype,buffer=message.data,strides=(message.step,4)).copy()
    raise RuntimeError(f'unsupported mono encoding {message.encoding}')


def scale_image(array, valid=None):
    a=array.astype(float)
    if valid is None:valid=np.isfinite(a)
    if not valid.any():return np.zeros(a.shape,np.uint8)
    lo,hi=np.percentile(a[valid],[1,99]);hi=max(hi,lo+1)
    return np.clip((a-lo)/(hi-lo)*255,0,255).astype(np.uint8)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output-dir',required=True,type=Path);ap.add_argument('--timeout',type=float,default=25);args=ap.parse_args()
    rclpy.init();node=rclpy.create_node('capture_rgb_ir_depth_diagnostic');msgs={};arrivals={}
    def cb(key):
        def receive(msg):msgs[key]=msg;arrivals[key]=time.monotonic()
        return receive
    for key,topic in [('rgb','/depth_cam/rgb/image_raw'),('ir','/depth_cam/ir/image_raw'),('depth','/depth_cam/depth/image_raw')]:
        node.create_subscription(RosImage,topic,cb(key),10)
    end=time.monotonic()+args.timeout
    try:
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            if len(msgs)==3 and max(arrivals.values())-min(arrivals.values())<.10:break
    finally:node.destroy_node();rclpy.shutdown()
    if len(msgs)!=3:raise SystemExit('missing streams: '+str(set(('rgb','ir','depth'))-set(msgs)))
    rgb=msgs['rgb'];image=np.ndarray((rgb.height,rgb.width,3),np.uint8,buffer=rgb.data,strides=(rgb.step,3,1)).copy()
    if rgb.encoding=='bgr8':image=image[:,:,::-1]
    elif rgb.encoding!='rgb8':raise RuntimeError('unexpected RGB encoding '+rgb.encoding)
    ir=mono_array(msgs['ir']);depth=mono_array(msgs['depth'])
    r,g,b=image[:,:,0].astype(float),image[:,:,1].astype(float),image[:,:,2].astype(float)
    red=largest_component((r>90)&(r>1.35*g)&(r>1.35*b)&(r-g>25))
    if ir.shape!=red.shape or depth.shape!=red.shape:raise RuntimeError(f'resolution mismatch rgb={red.shape} ir={ir.shape} depth={depth.shape}')
    depth_valid=np.isfinite(depth)&(depth>0)
    overlay=Image.fromarray(image,'RGB');draw=ImageDraw.Draw(overlay);yy,xx=np.where(red)
    draw.rectangle((int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())),outline='yellow',width=2)
    for y,x in zip(*np.where(red)):
        if depth_valid[y,x]:draw.point((int(x),int(y)),fill='lime')
        else:draw.point((int(x),int(y)),fill=(255,0,255))
    report={'encodings':{k:msgs[k].encoding for k in msgs},'receipt_span_s':max(arrivals.values())-min(arrivals.values()),
      'red_pixels':int(red.sum()),'red_bbox':[int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())],
      'depth_valid_red_pixels':int((red&depth_valid).sum()),'depth_valid_fraction':float(depth_valid[red].mean()),
      'depth_valid_percentiles':np.percentile(depth[red&depth_valid],[0,10,50,90,100]).tolist() if (red&depth_valid).any() else [],
      'ir_red_all_percentiles':np.percentile(ir[red],[0,10,50,90,100]).tolist(),
      'ir_red_valid_depth_percentiles':np.percentile(ir[red&depth_valid],[0,10,50,90,100]).tolist() if (red&depth_valid).any() else [],
      'ir_red_missing_depth_percentiles':np.percentile(ir[red&~depth_valid],[0,10,50,90,100]).tolist() if (red&~depth_valid).any() else [],
      'servo_command_sent':False,'camera_parameter_changed':False}
    args.output_dir.mkdir(parents=True,exist_ok=True)
    Image.fromarray(image).save(args.output_dir/'rgb.png')
    Image.fromarray(scale_image(ir)).save(args.output_dir/'ir.png')
    Image.fromarray(scale_image(depth,depth_valid)).save(args.output_dir/'depth.png')
    overlay.save(args.output_dir/'red_depth_validity.png')
    (args.output_dir/'stats.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2));print('saved',args.output_dir)
if __name__=='__main__':main()
