#!/usr/bin/env python3
"""Authorized v3->v4 static diagnostic upgrade. Container-local payload only.

Does not open serial itself or publish motion. Restarts vendor driver with
its documented initialization writes. Leaves journal on failure; no auto-retry.
"""
import base64
import hashlib
import json
import os
from pathlib import Path
import signal
import stat
import subprocess
import time

root=Path(__file__).resolve().parent
p=json.loads((root/'payload.json').read_text())
backup=root/'v3_backup';backup.mkdir(exist_ok=False)
j={'stage':'preflight','prior_driver_pid':p['old_pid'],'new_pid':None,
   'suspended_pids':p['suspended_pids'],'replaced_files':[],
   'motion_requested':False,'automatic_rollback':False}

def save():
    tmp=root/'journal.tmp';tmp.write_text(json.dumps(j,indent=2)+'\n');os.replace(tmp,root/'journal.json')

def argv(pid):return [x.decode() for x in (Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0') if x]

def owners():
    result=[]
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():continue
        try:
            for fd in (process/'fd').iterdir():
                if os.path.realpath(fd)==os.path.realpath('/dev/rrc'):
                    result.append(int(process.name));break
        except OSError:pass
    return sorted(set(result))

try:
    if argv(p['old_pid'])!=p['argv'] or owners()!=[p['old_pid']]:
        raise RuntimeError('v3 process or serial ownership changed')
    for pid in p['suspended_pids']:
        status=(Path('/proc')/str(pid)/'status').read_text()
        if 'T (stopped)' not in status:raise RuntimeError('upper process is not stopped')
    env=dict(x.decode().split('=',1) for x in (Path('/proc')/str(p['old_pid'])/'environ').read_bytes().split(b'\0') if b'=' in x)
    j['original_metadata']={}
    for item in p['files']:
        path=Path(item['path'])
        if item['v3_sha256'] is None:
            if path.exists():raise RuntimeError('new helper already exists')
        else:
            data=path.read_bytes()
            if path.is_symlink() or hashlib.sha256(data).hexdigest()!=item['v3_sha256']:
                raise RuntimeError('v3 file changed')
            (backup/path.name).write_bytes(data)
            info=path.stat();j['original_metadata'][path.name]={'path':str(path),
                'mode':stat.S_IMODE(info.st_mode),'uid':info.st_uid,'gid':info.st_gid,
                'sha256':item['v3_sha256']}
        data=base64.b64decode(item['content'])
        if hashlib.sha256(data).hexdigest()!=item['v4_sha256']:raise RuntimeError('v4 hash mismatch')
        compile(data,str(path),'exec')
    j['stage']='v3_backup_verified';save()
    os.kill(p['old_pid'],signal.SIGTERM)
    deadline=time.monotonic()+8
    while owners() and time.monotonic()<deadline:time.sleep(.05)
    if owners():raise RuntimeError('serial still held by prior driver')
    # Ensure old interpreter also stopped before replacing its modules.
    proc=Path('/proc')/str(p['old_pid'])
    if proc.exists():
        state=(proc/'status').read_text()
        if 'Z (zombie)' not in state:raise RuntimeError('old driver still running without serial')
    j['stage']='v3_stopped_serial_released';save()
    for item in p['files']:
        if item['v3_sha256']==item['v4_sha256']:continue
        path=Path(item['path']);temp=path.with_name(path.name+'.v4_tmp')
        with temp.open('xb') as f:f.write(base64.b64decode(item['content']))
        info=j['original_metadata'].get(path.name,{'mode':0o444,'uid':1000,'gid':1000})
        os.chmod(temp,info['mode']);os.chown(temp,info['uid'],info['gid']);os.replace(temp,path)
        j['replaced_files'].append(str(path));save()
    for item in p['files']:
        if hashlib.sha256(Path(item['path']).read_bytes()).hexdigest()!=item['v4_sha256']:
            raise RuntimeError('installed v4 differs')
    j['stage']='v4_files_verified';save()
    env['PYTHONDONTWRITEBYTECODE']='1'
    with (root/'v4_driver.log').open('ab',buffering=0) as log:
        child=subprocess.Popen(p['argv'],cwd='/home/ubuntu',env=env,stdout=log,stderr=subprocess.STDOUT,
                               start_new_session=True,user=1000,group=1000)
    j['new_pid']=child.pid;j['candidate_argv']=p['argv'];j['stage']='v4_starting';save()
    time.sleep(3)
    if child.poll() is not None:raise RuntimeError('v4 exited: '+str(child.returncode))
    if owners()!=[child.pid]:raise RuntimeError('v4 serial ownership mismatch')
    j['stage']='v4_running_static_no_request_called';save()
    print(json.dumps({'stage':j['stage'],'new_pid':child.pid,'serial_owners':owners(),
                      'v3_backup':str(backup),'changed_files':j['replaced_files']}),flush=True)
except Exception as exc:
    j['failure_stage']=j['stage'];j['stage']='stopped_requires_inspection';j['error']=str(exc);save();raise
