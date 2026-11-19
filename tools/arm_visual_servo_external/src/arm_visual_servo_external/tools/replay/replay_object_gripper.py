"""Real-image replay of RGB object and lower-frame gripper proxy candidates.
Offline only. Proxy midpoint is not a contact/grasp reference.
"""
import argparse
from pathlib import Path
import json
import hashlib
import numpy as np
from PIL import Image,ImageDraw
from arm_visual_servo_external.vision.image_observation import detect_red
from arm_visual_servo_external.vision.gripper_observation import detect_gripper,object_to_gripper_proxy_error


def replay(path,out):
    path=Path(path);out=Path(out);out.mkdir(exist_ok=False)
    b=path.read_bytes();a=np.array(Image.open(path).convert('RGB'));fid='offline:'+hashlib.sha256(b).hexdigest()
    obj=detect_red(a,frame_id=fid);grip=detect_gripper(a,frame_id=fid)
    try:proxy_error=object_to_gripper_proxy_error(obj,grip);error_state='candidate_proxy_only_not_grasp_error'
    except ValueError as e:proxy_error=None;error_state=str(e)
    d=Image.fromarray(a);dr=ImageDraw.Draw(d)
    if obj.bbox_xyxy_px:dr.rectangle(obj.bbox_xyxy_px,outline='cyan',width=2)
    for c in grip.candidates:
        color='yellow' if not c.touches_border else 'red'
        dr.rectangle(c.bbox_xyxy_px,outline=color,width=2)
        x,y=c.center_xy_px;dr.ellipse([x-3,y-3,x+3,y+3],outline=color,width=2)
    dr.text((8,8),'cyan=red object silhouette; yellow/red=dark gripper candidates',fill='yellow')
    dr.text((8,25),'proxy geometry incomplete/ambiguous: HOLD; no grasp center inferred',fill='yellow')
    d.save(out/'annotated.png')
    result={'schema':'aurora-object-gripper-proxy-replay-v1','source':str(path),'source_sha256':hashlib.sha256(b).hexdigest(),'object':{'center_xy_px':obj.center_xy_px,'bbox_xyxy_px':obj.bbox_xyxy_px,'component_pixels':obj.component_pixels,'definition':obj.center_definition},'gripper':{'proxy_visible':grip.proxy_visible,'complete_visible':grip.complete_visible,'reasons':grip.reasons,'candidate_components':[{'bbox_xyxy_px':c.bbox_xyxy_px,'center_xy_px':c.center_xy_px,'pixels':c.pixels,'touches_border':c.touches_border} for c in grip.candidates],'definition':grip.feature_definition},'object_to_proxy_error_px':proxy_error,'error_semantics':error_state,'status':'HOLD' if not grip.proxy_visible else 'PROXY_ONLY','robot_contacted':False,'motion_sent':False,'live_timestamps_assigned':False}
    (out/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n');return result

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--image',required=True,type=Path);p.add_argument('--output-dir',required=True,type=Path);x=p.parse_args();print(json.dumps(replay(x.image,x.output_dir),indent=2,ensure_ascii=False))
