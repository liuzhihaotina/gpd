#!/usr/bin/env python3
"""Collect fresh local holdout poses for D435i hand-eye validation."""
import json, subprocess, sys, time, importlib.util
from pathlib import Path
SRC=Path(__file__).resolve().parent/'d435i_handeye_collect_batch.py'
spec=importlib.util.spec_from_file_location('collector',SRC); c=importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
HOME=c.HOME
POSES=[
 ('validation_a',{6:492,5:615,4:792,3:76,2:500,1:300}),
 ('validation_b',{6:508,5:625,4:778,3:86,2:500,1:300}),
 ('validation_c',{6:500,5:610,4:798,3:88,2:500,1:300}),
]
def main():
 out=Path('/ws/docs/真机/tmp/data')/f'd435i_handeye_validation_{time.strftime("%Y%m%d_%H%M%S")}';out.mkdir();results=[];prev=HOME.copy()
 try:
  for name,target in POSES:
   print(f'=== move {name} target={target} ===',flush=True);md=c.move_pose(target,prev);results.append(c.capture_sample(out,name,md));prev=target
 finally:
  subprocess.run([sys.executable,str(SRC.parent/'return_home_safe.py')],check=False,timeout=100)
 summary={'schema':'d435i-handeye-fresh-validation-v1','output':str(out),'results':[{'sample_id':r['sample_id'],'accepted':r['accepted'],'detected_frames':r['detected_frames']} for r in results],'servo_command_sent':True};(out/'collection_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
