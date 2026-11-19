#!/usr/bin/env python3
"""Repeatability check for one D435i hand-eye pose; return home."""
import json, subprocess, sys, time, importlib.util
from pathlib import Path
SRC=Path(__file__).resolve().parent/'d435i_handeye_collect_batch.py'
spec=importlib.util.spec_from_file_location('collector',SRC); c=importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
HOME=c.HOME
TARGET={6:500,5:620,4:850,3:70,2:500,1:300}
def main():
 out=Path('/ws/docs/真机/tmp/data')/f'd435i_handeye_repeatability_{time.strftime("%Y%m%d_%H%M%S")}';out.mkdir()
 fk_data=[]; current=HOME.copy()
 try:
  for i,route in enumerate(('direct','return_and_repeat'),1):
   print(f'=== {route}: move target ===',flush=True)
   md=c.move_pose(TARGET,current)
   r=c.capture_sample(out,f'back_high_repeat_{i}',md)
   fk_data.append({'sample_id':r['sample_id'],'accepted':r['accepted'],'detected_frames':r['detected_frames'],'fk':r['fk'],'rows':r['rows']})
   print('=== return home between repeats ===',flush=True)
   subprocess.run([sys.executable,str(SRC.parent/'return_home_safe.py')],check=False,timeout=100)
   current=HOME.copy()
 except Exception:
  raise
 finally:
  try:
   subprocess.run([sys.executable,str(SRC.parent/'return_home_safe.py')],check=False,timeout=100)
  except Exception as exc: print(f'home recovery error: {exc}',file=sys.stderr)
 (out/'summary.json').write_text(json.dumps({'schema':'d435i-handeye-repeatability-v1','target':TARGET,'samples':fk_data,'servo_command_sent':True},indent=2))
 print(json.dumps({'out':str(out),'samples':[(x['sample_id'],x['accepted'],x['detected_frames']) for x in fk_data]},indent=2))
if __name__=='__main__':main()
