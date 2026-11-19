#!/usr/bin/env python3
"""Collect supplemental D435i hand-eye samples; always return home."""
import json, sys, time, subprocess
from pathlib import Path
import importlib.util
SRC=Path(__file__).resolve().parent/'d435i_handeye_collect_batch.py'
spec=importlib.util.spec_from_file_location('collector',SRC); c=importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
HOME=c.HOME
POSES=[
 ('extra_left_mid',{6:460,5:590,4:820,3:125,2:500,1:300}),
 ('extra_right_mid',{6:540,5:610,4:830,3:95,2:500,1:300}),
 ('extra_center_pitch',{6:500,5:600,4:800,3:135,2:500,1:300}),
]
def main():
 out=Path('/ws/docs/真机/tmp/data')/f'd435i_handeye_extra_{time.strftime("%Y%m%d_%H%M%S")}';out.mkdir()
 results=[];previous=HOME.copy()
 try:
  for name,target in POSES:
   print(f'=== move {name} target={target} ===',flush=True)
   md=c.move_pose(target,previous)
   results.append(c.capture_sample(out,name,md));previous=target
 finally:
  print('=== return home ===',flush=True)
  subprocess.run([sys.executable,str(SRC.parent/'return_home_safe.py')],check=False,timeout=100)
 summary={'schema':'d435i-handeye-extra-v1','output':str(out),'results':[{'sample_id':r['sample_id'],'accepted':r['accepted'],'detected_frames':r['detected_frames']} for r in results],'servo_command_sent':True}
 (out/'collection_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
