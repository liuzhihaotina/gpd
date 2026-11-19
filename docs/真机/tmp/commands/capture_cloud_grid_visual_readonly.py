#!/usr/bin/env python3
"""Capture one synchronized camera bundle plus cached-target context; no writes."""
import json,time,os
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import Image,PointCloud2,CameraInfo
from sensor_msgs_py import point_cloud2
from servo_controller_msgs.msg import ServoStateList
from kinematics_msgs.srv import GetRobotPose
root=Path(__file__).resolve().parent
rclpy.init();n=rclpy.create_node('pointcloud_grid_visualization_readonly');latest={};cache={};receipt={}
def receive(key):
 def cb(m):latest[key]=m;receipt[key]=time.monotonic()
 return cb
subs=[n.create_subscription(t,topic,receive(k),10) for t,topic,k in [(Image,'/depth_cam/rgb/image_raw','rgb'),(PointCloud2,'/depth_cam/depth_registered/points','cloud'),(CameraInfo,'/depth_cam/rgb/camera_info','info')]]
def servo(m):
 for s in m.servo_state:cache[int(s.id)]=int(s.position)
 receipt['cache']=time.monotonic()
subs.append(n.create_subscription(ServoStateList,'/controller_manager/servo_states',servo,10))
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
try:
 end=time.monotonic()+15
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.1)
  if all(k in latest for k in ('rgb','cloud','info')) and len(cache)==6 and abs(stamp(latest['rgb'])-stamp(latest['cloud']))<.03 and time.monotonic()-receipt['cache']<1:break
 else:raise RuntimeError('synchronized camera or cache unavailable')
 rgb=latest['rgb'];cloud=latest['cloud'];info=latest['info'];before=dict(cache)
 image=np.ndarray((rgb.height,rgb.width,3),dtype=np.uint8,buffer=rgb.data,strides=(rgb.step,3,1)).copy()
 if rgb.encoding=='bgr8':image=image[:,:,::-1].copy()
 elif rgb.encoding!='rgb8':raise RuntimeError('unexpected RGB encoding')
 arr=point_cloud2.read_points(cloud,field_names=('x','y','z'),skip_nans=True)
 if getattr(arr.dtype,'names',None):points=np.column_stack([arr[k] for k in ('x','y','z')]).astype(np.float32)
 else:points=np.asarray(list(arr),dtype=np.float32).reshape(-1,3)
 c=n.create_client(GetRobotPose,'/kinematics/get_current_pose')
 if not c.wait_for_service(timeout_sec=4):raise RuntimeError('cached FK unavailable')
 f=c.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=6)
 if not f.done() or f.result() is None:raise RuntimeError('cached FK timeout')
 response=f.result();p=response.pose
 if not response.success or not response.solution:raise RuntimeError('cached FK failed')
 if cache!=before:raise RuntimeError('target cache changed during capture')
 record={'schema':'camera-cloud-cached-fk-visualization-v1','boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'cache_id6_to_id1':[cache[i] for i in (6,5,4,3,2,1)],'cached_fk_xyz_wxyz':[p.position.x,p.position.y,p.position.z,p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z],'cached_fk_is_measurement':False,'actual_arrival_verified':False,'rgb_stamp':stamp(rgb),'cloud_stamp':stamp(cloud),'gap_s':abs(stamp(rgb)-stamp(cloud)),'cloud_frame':cloud.header.frame_id,'rgb_frame':rgb.header.frame_id,'point_count':len(points),'hardware_queries':0,'servo_command_sent':False}
 with (root/'frame.npz').open('xb') as file:np.savez_compressed(file,rgb=image,points=points,K=np.array(info.k).reshape(3,3),D=np.array(info.d))
 (root/'capture.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record),flush=True)
finally:n.destroy_node();rclpy.shutdown()
