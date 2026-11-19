#!/usr/bin/env python3
"""Exact-stamp RGB/IR/depth response audit; no motion or parameter changes."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from servo_controller_msgs.msg import ServoStateList
from sample_online_red_object_pose import red_mask_and_axis


def mono(msg):
    if msg.encoding in ('mono8','8UC1'):
        return np.ndarray((msg.height,msg.width),np.uint8,buffer=msg.data,strides=(msg.step,1)).copy()
    if msg.encoding in ('mono16','16UC1'):
        dt='>u2' if msg.is_bigendian else '<u2'
        return np.ndarray((msg.height,msg.width),dt,buffer=msg.data,strides=(msg.step,2)).copy()
    raise ValueError(msg.encoding)


def rgb_array(msg):
    a=np.ndarray((msg.height,msg.width,3),np.uint8,buffer=msg.data,strides=(msg.step,3,1)).copy()
    return a[:,:,::-1] if msg.encoding=='bgr8' else a


def percentiles(v):
    v=np.asarray(v); return np.percentile(v,[0,10,50,90,100]).tolist() if len(v) else []


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output-dir',required=True,type=Path);ap.add_argument('--frames',type=int,default=8);ap.add_argument('--timeout',type=float,default=45);args=ap.parse_args();args.output_dir.mkdir(parents=True,exist_ok=False)
    rclpy.init();node=rclpy.create_node('ir_depth_response_audit');caches={k:{} for k in ('rgb','ir','depth')};latest={};servos={};rows=[];errors=[];used=set();expected={6:500,5:600,4:825,3:110,2:500,1:300}
    def cb(k):
        def receive(msg):
            stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec);caches[k][stamp]=msg
            while len(caches[k])>16: del caches[k][next(iter(caches[k]))]
        return receive
    for k,t in (('rgb','/depth_cam/rgb/image_raw'),('ir','/depth_cam/ir/image_raw'),('depth','/depth_cam/depth/image_raw')): node.create_subscription(Image,t,cb(k),qos_profile_sensor_data)
    for k,t in (('rgb_info','/depth_cam/rgb/camera_info'),('depth_info','/depth_cam/depth/camera_info')): node.create_subscription(CameraInfo,t,lambda m,k=k:latest.update({k:m}),qos_profile_sensor_data)
    node.create_subscription(ServoStateList,'/controller_manager/servo_states',lambda m:servos.update({int(s.id):int(s.position) for s in m.servo_state}),10)
    try:
        end=time.monotonic()+args.timeout
        while time.monotonic()<end and len(rows)<args.frames:
            rclpy.spin_once(node,timeout_sec=.05)
            if not all(k in latest for k in ('rgb_info','depth_info')) or not all(k in servos for k in expected): continue
            if any(abs(servos[k]-v)>8 for k,v in expected.items()): errors.append('arm not home');break
            common=set.intersection(*(set(caches[k]) for k in caches))-used
            if not common: continue
            stamp=max(common);used.add(stamp)
            try:
                rgb=rgb_array(caches['rgb'][stamp]);ir=mono(caches['ir'][stamp]);depth=mono(caches['depth'][stamp]);mask,center,_,_,_,bbox=red_mask_and_axis(caches['rgb'][stamp]);valid=depth>0
                if ir.shape!=mask.shape or depth.shape!=mask.shape: raise ValueError('shape mismatch')
                x0,y0,x1,y1=bbox; yy,xx=np.indices(mask.shape); box=(xx>=x0)&(xx<=x1)&(yy>=y0)&(yy<=y1); inside=mask
                # RGB silhouette split: upper/lower halves are geometric diagnostics only.
                upper=inside & (yy <= y0 + 0.55*(y1-y0)); lower=inside & ~upper
                row={'stamp':[stamp[0],stamp[1]],'rgb_center_px':center.tolist(),'bbox':bbox,'red_pixels':int(inside.sum()),'red_valid_depth':int((inside&valid).sum()),'red_valid_fraction':float(valid[inside].mean()),'red_ir_percentiles':percentiles(ir[inside]),'red_missing_ir_percentiles':percentiles(ir[inside&~valid]),'red_valid_ir_percentiles':percentiles(ir[inside&valid]),'red_ir_zero_fraction':float((ir[inside]==0).mean()),'red_ir_high_250_fraction':float((ir[inside]>=250).mean()),'bbox_valid_fraction':float(valid[box].mean()),'upper_valid_fraction':float(valid[upper].mean()),'lower_valid_fraction':float(valid[lower].mean()),'upper_ir_percentiles':percentiles(ir[upper]),'lower_ir_percentiles':percentiles(ir[lower]),'depth_valid_total_fraction':float(valid.mean())}
                rows.append(row)
                if len(rows)==1: np.savez_compressed(args.output_dir/'synchronized_frame.npz',rgb=rgb,ir=ir,depth_mm=depth,mask=inside)
                print(json.dumps(row),flush=True)
            except Exception as e: errors.append(f'{type(e).__name__}: {e}')
    finally: node.destroy_node();rclpy.shutdown()
    result={'schema':'exact-ir-depth-response-audit-v1','samples':rows,'errors':errors,'frames_requested':args.frames,'frames_collected':len(rows),'servo_feedback_latest':servos,'stable_at_required_home':all(servos.get(k)==v for k,v in expected.items()),'servo_command_sent':False,'camera_parameter_changed':False}
    (args.output_dir/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    raise SystemExit(0 if len(rows)==args.frames and not errors else 2)

if __name__=='__main__':main()
