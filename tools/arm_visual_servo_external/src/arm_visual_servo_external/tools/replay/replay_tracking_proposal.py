"""Offline replay of current object/fingertip proxy tracking proposal.
No hardware, command or live timestamp.
"""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image
from arm_visual_servo_external.vision.image_observation import detect_red
from arm_visual_servo_external.vision.gripper_observation import detect_gripper
from arm_visual_servo_external.protocol.bus_owner import Sample,Snapshot
from arm_visual_servo_external.vision.tracking_proposal import propose_tracking_step

p=argparse.ArgumentParser();p.add_argument('--image',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
a.output_dir.mkdir(exist_ok=False);rgb=np.array(Image.open(a.image).convert('RGB'));f=detect_red(rgb,frame_id='offline-frame');g=detect_gripper(rgb,frame_id='offline-frame')
# synthetic measured snapshot is deliberately absent: proposal must HOLD.
r=propose_tracking_step(f,g,None,np.eye(2),[6,5],now=0.,model_reference_id='offline')
out={'schema':'aurora-tracking-proposal-offline-replay-v1','source_image':str(a.image),'object_center_px':f.center_xy_px,'gripper_proxy_center_px':g.center_xy_px,'proxy_visible':g.proxy_visible,'complete_visible':g.complete_visible,'proposal':r,'synthetic_snapshot_used':False,'robot_contacted':False,'motion_sent':False,'execution_allowed':False}
(a.output_dir/'result.json').write_text(json.dumps(out,indent=2,ensure_ascii=False)+'\n');print(json.dumps(out,indent=2,ensure_ascii=False))
