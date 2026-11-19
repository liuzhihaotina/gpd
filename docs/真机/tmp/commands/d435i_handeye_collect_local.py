#!/usr/bin/env python3
"""Collect local D435i hand-eye samples around the selected observation pose."""
import json, subprocess, sys, time, importlib.util
from pathlib import Path
SRC=Path(__file__).resolve().parent/'d435i_handeye_collect_batch.py'
spec=importlib.util.spec_from_file_location('collector',SRC); c=importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
HOME=c.HOME
POSES=[
 ('candidate',{6:500,5:620,4:785,3:80,2:500,1:300}),
 ('yaw_left',{6:485,5:620,4:785,3:80,2:500,1:300}),
 ('yaw_right',{6:515,5:620,4:785,3:80,2:500,1:300}),
 ('depth_near',{6:500,5:605,4:785,3:80,2:500,1:300}),
 ('depth_far',{6:500,5:635,4:785,3:80,2:500,1:300}),
 ('link_left',{6:500,5:620,4:770,3:80,2:500,1:300}),
 ('link_right',{6:500,5:620,4:800,3:80,2:500,1:300}),
 ('pitch_up',{6:500,5:620,4:785,3:70,2:500,1:300}),
 ('pitch_down',{6:500,5:620,4:785,3:90,2:500,1:300}),
 ('holdout_combo_left',{6:490,5:610,4:800,3:90,2:500,1:300}),
 ('holdout_combo_right',{6:510,5:630,4:770,3:70,2:500,1:300}),
]
def main():
 out=Path('/ws/docs/真机/tmp/data')/f'd435i_handeye_local_{time.strftime("%Y%m%d_%H%M%S")}';out.mkdir()
 results=[];previous=HOME.copy()
 try:
  for name,target in POSES:
   print(f'=== move {name} target={target} ===',flush=True)
   md=c.move_pose(target,previous)
   results.append(c.capture_sample(out,name,md));previous=target
 finally:
  print('=== return home ===',flush=True)
  subprocess.run([sys.executable,str(SRC.parent/'return_home_safe.py')],check=False,timeout=100)
 summary={'schema':'d435i-handeye-local-v1','output':str(out),'base_pose':POSES[0][1],'holdout':['holdout_combo_left','holdout_combo_right'],'results':[{'sample_id':r['sample_id'],'accepted':r['accepted'],'detected_frames':r['detected_frames']} for r in results],'servo_command_sent':True}
 (out/'collection_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
