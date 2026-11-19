#!/usr/bin/env python3
"""Local v3->v4 application and exact v3 rollback rehearsal. No robot I/O."""
import argparse
import ast
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def digest(data):return hashlib.sha256(data).hexdigest()


def validate(v3,v4,output):
    if output.exists():raise ValueError('refuse overwrite')
    m3=json.loads((v3/'manifest.json').read_text());m4=json.loads((v4/'manifest.json').read_text())
    source3=v3/'candidate/ros_robot_controller';source4=v4/'candidate/ros_robot_controller'
    for root,manifest in [(source3,m3),(source4,m4)]:
        for name,entry in manifest['files'].items():
            data=(root/name).read_bytes()
            if digest(data)!=entry['candidate_sha256']:raise ValueError('candidate changed: '+name)
            ast.parse(data)
    removed=set(m3['files'])-set(m4['files'])
    if removed:raise ValueError('unexpected removed modules')
    new=set(m4['files'])-set(m3['files'])
    if new!={'servo_read_one_request.py'}:raise ValueError('unexpected new modules')
    changed=[n for n in m3['files'] if m3['files'][n]['candidate_sha256']!=m4['files'][n]['candidate_sha256']]
    if changed!=['ros_robot_controller_node.py']:raise ValueError('unexpected v3 changes: '+str(changed))
    delta=[]
    for name in [*changed,*sorted(new)]:
        before=(source3/name).read_text() if name not in new else ''
        after=(source4/name).read_text()
        delta.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),
              fromfile='a/ros_robot_controller/'+name,tofile='b/ros_robot_controller/'+name))
    with tempfile.TemporaryDirectory() as temp:
        temp=Path(temp);package=temp/'ros_robot_controller';shutil.copytree(source3,package)
        patch=temp/'transition.patch';patch.write_text(''.join(delta))
        subprocess.run(['patch','--dry-run','--batch','-p1','-i',str(patch)],cwd=temp,
                       capture_output=True,text=True,check=True,timeout=10)
        subprocess.run(['patch','--batch','-p1','-i',str(patch)],cwd=temp,
                       capture_output=True,text=True,check=True,timeout=10)
        for name,item in m4['files'].items():
            if digest((package/name).read_bytes())!=item['candidate_sha256']:
                raise ValueError('upgraded bytes differ')
        for name in changed:shutil.copyfile(source3/name,package/name)
        for name in new:(package/name).unlink()
        for name,item in m3['files'].items():
            if digest((package/name).read_bytes())!=item['candidate_sha256']:
                raise ValueError('rollback bytes differ')
        if {p.name for p in package.glob('*.py')}!={p.name for p in source3.glob('*.py')}:
            raise ValueError('rollback module list differs')
    output.mkdir(parents=True)
    (output/'v3_to_v4.patch').write_text(''.join(delta))
    info={'schema':'servo-v3-v4-offline-transition-v1','v3_bundle':str(v3),'v4_bundle':str(v4),
          'v3_manifest_sha256':digest((v3/'manifest.json').read_bytes()),
          'v4_manifest_sha256':digest((v4/'manifest.json').read_bytes()),
          'existing_files_changed':changed,'new_files':sorted(new),
          'core_sdk_transport_unchanged':True,'forward_dry_run_passed':True,
          'applied_all_v4_file_hashes_match':True,'exact_v3_rollback_verified':True,
          'runtime_modified':False,'robot_connected':False,'motion_sent':False,
          'deployment_authorized':False,
          'required_runtime_actions_if_authorized':['verify current v3 driver process/hash/serial owner',
              'backup current v3 files and process state; original vendor backup is a different rollback target',
              'stop only v3 diagnostic process, keep upper processes paused and camera running',
              'replace node plus add request validator after hash check',
              'restart static diagnostic once; inherited vendor initialization writes still occur',
              'verify opt-in services and make one explicitly scoped single-ID position request',
              'stop on first invalid response; no auto-iteration or retry']}
    (output/'validation.json').write_text(json.dumps(info,indent=2)+'\n')
    return info


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--v3',type=Path,required=True);p.add_argument('--v4',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
    print(json.dumps(validate(a.v3,a.v4,a.output_dir),indent=2))
