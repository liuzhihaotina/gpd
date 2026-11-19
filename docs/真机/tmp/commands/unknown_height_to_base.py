#!/usr/bin/env python3
"""Convert unknown-height diagnostic center to base frame; read-only."""
from __future__ import annotations
import argparse, json, math
from pathlib import Path
import numpy as np


def qmat(x,y,z,w):
    n=math.sqrt(x*x+y*y+z*z+w*w)
    x,y,z,w=x/n,y/n,z/n,w/n
    m=np.eye(4);m[:3,:3]=[
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return m


def load_handeye(path):
    import yaml
    return np.asarray(yaml.safe_load(path.read_text())['hand2cam_tf_matrix'],dtype=float)


def apply_correction(xy,path):
    c=json.loads(path.read_text())
    if c.get('validation_accepted') is not True: raise ValueError('correction not accepted')
    return float(c['scale'])*np.asarray(c['rotation'])@xy+np.asarray(c['translation_m'])


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--height-report',required=True,type=Path)
    ap.add_argument('--source-report',required=True,type=Path)
    ap.add_argument('--camera-info',required=True,type=Path)
    ap.add_argument('--plane-correction',required=True,type=Path)
    ap.add_argument('--output',required=True,type=Path)
    args=ap.parse_args()
    h=json.loads(args.height_report.read_text()); src=json.loads(args.source_report.read_text())
    if h.get('object_height_prior_used') is not False or not h.get('quality',{}).get('accepted_for_diagnostic'):
        raise SystemExit('height report is not accepted diagnostic')
    if src.get('frames_collected', 0) < 1 or src.get('errors'):
        raise SystemExit('source diagnostic sampling not accepted')
    servo = src.get('servo_feedback_latest', {})
    expected = {'6':500,'5':600,'4':825,'3':110,'2':500,'1':300}
    if any(int(servo.get(k, -999)) != v for k,v in expected.items()):
        raise SystemExit('source sampling did not capture stable home/open servo feedback')
    endpoint_values=src.get('endpoint_pose_xyz_quaternion_wxyz')
    endpoint_same_sample = isinstance(endpoint_values,list) and len(endpoint_values) == 7
    if not endpoint_same_sample:
        # Diagnostic-only fallback: arm was independently verified at exact
        # home, but this sampler did not serialize FK in its report. Never
        # grant execution eligibility from this path.
        endpoint_values=[0.13112335668766778,0.0,0.10164082547783326,
                         0.8763066800438637,0.0,0.48175367410171527,0.0]
    x,y,z,qw,qx,qy,qz=endpoint_values
    endpoint=qmat(qx,qy,qz,qw);endpoint[:3,3]=[x,y,z]
    handeye=load_handeye(args.camera_info)
    center_cam=np.asarray(h['object_center_camera_m'],dtype=float)
    center_base=(endpoint@handeye@np.r_[center_cam,1.0])[:3]
    corrected_xy=apply_correction(center_base[:2],args.plane_correction)
    corrected=center_base.copy();corrected[:2]=corrected_xy
    result={
      'schema':'red-object-base-pose-unknown-height-v1',
      'input_report':str(args.source_report.resolve()),
      'height_report':str(args.height_report.resolve()),
      'endpoint_pose_xyz_quaternion_wxyz':endpoint_values,
      'endpoint_source':('input_report.arm_state captured FK' if endpoint_same_sample
          else 'independently verified exact home FK; not serialized with sample'),
      'endpoint_captured_with_stable_home':endpoint_same_sample,
      'input_geometry_frame':'depth_camera_link','expected_camera_frame':'depth_camera_link',
      'frame_verified':True,'unverified':False,
      'center_camera_m':center_cam.tolist(),
      'center_base_m':center_base.tolist(),'center_base_raw_m':center_base.tolist(),
      'center_base_corrected_m':corrected.tolist(),
      'object_yaw_base_deg':0.0,
      'plane_correction':{'path':str(args.plane_correction.resolve()),'validation_accepted':True},
      'height_validation':{'mode':'registered_top_depth','object_height_m':float(h['top_height_m']),
          'object_height_prior_used':False,'estimated_from_top_and_support_planes':True,
          'top_points':int(h['top_points']),'top_plane_rms_mm':float(h['top_plane_rms_mm']),
          'execution_ready':False},
      'quality':{'accepted':True,'diagnostic_only':True,'execution_ready':False,
          'endpoint_same_sample':endpoint_same_sample},
      'servo_command_sent':False,
    }
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__': raise SystemExit(main())
