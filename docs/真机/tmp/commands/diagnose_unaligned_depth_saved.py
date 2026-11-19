#!/usr/bin/env python3
"""Save one exact RGB/depth frame and analyze raw depth->RGB projection."""
import argparse,json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from PIL import Image as PILImage,ImageDraw
from sample_red_depth_projection import largest_component,undistort_pixels,distort_project,T_RGB_DEPTH

def arr(msg):
 if msg.encoding=='bgr8':
  a=np.ndarray((msg.height,msg.width,3),np.uint8,buffer=msg.data,strides=(msg.step,3,1)).copy();return a[:,:,::-1]
 dt='>u2' if msg.is_bigendian else '<u2';return np.ndarray((msg.height,msg.width),dt,buffer=msg.data,strides=(msg.step,2)).copy()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output-dir',type=Path,required=True);ap.add_argument('--frames',type=int,default=8);ap.add_argument('--timeout',type=float,default=45);args=ap.parse_args();args.output_dir.mkdir(parents=True,exist_ok=False)
 rclpy.init();n=rclpy.create_node('unaligned_depth_saved_audit');m={};t={};rows=[];last=None
 def cb(k):
  def f(x):m[k]=x;t[k]=time.monotonic()
  return f
 for k,typ,topic in [('rgb',Image,'/depth_cam/rgb/image_raw'),('depth',Image,'/depth_cam/depth/image_raw'),('rgbci',CameraInfo,'/depth_cam/rgb/camera_info'),('depthci',CameraInfo,'/depth_cam/depth/camera_info')]:n.create_subscription(typ,topic,cb(k),qos_profile_sensor_data)
 try:
  end=time.monotonic()+args.timeout
  while time.monotonic()<end and len(rows)<args.frames:
   rclpy.spin_once(n,timeout_sec=.05)
   if len(m)<4 or abs(t['rgb']-t['depth'])>.08:continue
   stamp=(m['rgb'].header.stamp.sec,m['rgb'].header.stamp.nanosec)
   if stamp==last:continue
   last=stamp;rgb=arr(m['rgb']);raw=arr(m['depth']);red,green,blue=rgb[:,:,0].astype(float),rgb[:,:,1].astype(float),rgb[:,:,2].astype(float);mask=largest_component((red>90)&(red>1.35*green)&(red>1.35*blue)&(red-green>25));
   valid=raw>0;v,u=np.where(valid);z=raw[v,u].astype(float)/1000;ci=m['depthci'];xn,yn=undistort_pixels(u.astype(float),v.astype(float),ci);dp=np.column_stack((xn*z,yn*z,z,np.ones(len(z))));rp=(T_RGB_DEPTH@dp.T).T[:,:3];front=rp[:,2]>.01;rp=rp[front];pu,pv=distort_project(rp,m['rgbci']);pu=np.rint(pu).astype(int);pv=np.rint(pv).astype(int);inside=(pu>=0)&(pu<rgb.shape[1])&(pv>=0)&(pv<rgb.shape[0]);pu,pv,rp=pu[inside],pv[inside],rp[inside];hit=mask[pv,pu];h=rp[hit];
   row={'stamp':[stamp[0],stamp[1]],'red_pixels':int(mask.sum()),'raw_valid':int(valid.sum()),'projected_points':len(rp),'projected_red_points':int(hit.sum()),'projected_red_fraction':float(hit.sum()/max(mask.sum(),1)),'projected_red_z_percentiles_mm':np.percentile(h[:,2]*1000,[0,10,50,90,100]).tolist() if len(h) else []}
   rows.append(row)
   if len(rows)==1:
    np.savez_compressed(args.output_dir/'synchronized_frame.npz',rgb=rgb,depth_mm=raw,projected_rgb=rp,projected_u=pu,projected_v=pv,projected_red=hit,red_mask=mask)
    im=PILImage.fromarray(rgb);d=ImageDraw.Draw(im)
    for x,y in zip(pu[hit],pv[hit]):d.point((int(x),int(y)),fill=(0,255,0))
    yy,xx=np.where(mask);d.rectangle((int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())),outline='yellow',width=2);im.save(args.output_dir/'projected_depth_on_rgb.png')
   print(json.dumps(row),flush=True)
 finally:n.destroy_node();rclpy.shutdown()
 result={'schema':'unaligned-depth-saved-audit-v1','samples':rows,'frames_collected':len(rows),'servo_command_sent':False,'camera_parameter_changed':False}
 (args.output_dir/'report.json').write_text(json.dumps(result,indent=2)+'\n');raise SystemExit(0 if len(rows)==args.frames else 2)
if __name__=='__main__':main()
