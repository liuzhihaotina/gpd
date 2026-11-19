#!/usr/bin/env python3
"""Replay real saved RGB. No network/camera/serial and no live timestamps."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from arm_visual_servo_external.vision.image_observation import detect_red, bind_reference
from arm_visual_servo_external.vision.readiness_supervisor import ReadinessSupervisor


def replay(image_path, output_dir):
    image_path = Path(image_path); root = Path(output_dir); root.mkdir(exist_ok=False)
    rgb = np.array(Image.open(image_path).convert('RGB'))
    features = detect_red(rgb, frame_id='offline:'+hashlib.sha256(image_path.read_bytes()).hexdigest())
    observation, reasons = bind_reference(features, None, None, clock=lambda:0.)
    supervisor = ReadinessSupervisor(clock=lambda:0., boot_id='offline-no-live-boot', reference_id='unavailable')
    readiness = supervisor.check(snapshot=None, observation=observation, features=features, boot_id='offline-no-live-boot')
    result = {'schema':'external-servo-real-image-offline-replay-v1',
        'source_image':str(image_path), 'source_sha256':hashlib.sha256(image_path.read_bytes()).hexdigest(),
        'features':asdict(features), 'grasp_reference_rejection':reasons, 'readiness':readiness,
        'image_center_used_as_grasp_center':False, 'robot_contacted':False,
        'servo_command_sent':False, 'source_retimed_as_live':False}
    (root/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    image = Image.fromarray(rgb); draw = ImageDraw.Draw(image)
    if features.bbox_xyxy_px:
        draw.rectangle(features.bbox_xyxy_px, outline='cyan', width=2)
        x,y=features.center_xy_px
        draw.ellipse([x-4,y-4,x+4,y+4],outline='yellow',width=2)
    draw.text((10,10),'RGB object candidate only / NOT grasp reference',fill='yellow')
    draw.text((10,28),'HOLD: offline image, no measured state, no valid grasp reference',fill='yellow')
    image.save(root/'object_candidate.png')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--image',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
    print(json.dumps(replay(a.image,a.output_dir),indent=2))
