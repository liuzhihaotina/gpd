#!/usr/bin/env python3
"""Explicitly authorized one-off deployment payload; reads payload.json beside it.

Run only inside robot container as root after reviewing captured PIDs/hashes.
No motion publication; restarting vendor node retains documented startup writes.
On failure leaves journal; never automatically restarts or restores motion.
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
payload=json.loads((root/'payload.json').read_text())
backup=root/'backup';backup.mkdir(exist_ok=False)
journal={'stage':'preflight','motion_requested':False,'original_processes':payload['processes'],
         'suspended_pids':[],'replaced_files':[],'new_pid':None}

def save():
    temp=root/'journal.tmp';temp.write_text(json.dumps(journal,indent=2)+'\n');os.replace(temp,root/'journal.json')

def cmdline(pid):
    return (Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')[:-1]

def owners():
    result=[];device=os.path.realpath('/dev/rrc')
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            for fd in (p/'fd').iterdir():
                try:
                    if os.path.realpath(fd)==device:result.append(int(p.name));break
                except OSError:pass
        except OSError:pass
    return sorted(set(result))

try:
    # Verify all inputs before any signal or write.
    for proc in payload['processes']:
        if cmdline(proc['pid'])!=[x.encode() for x in proc['argv']]:
            raise RuntimeError('process identity changed')
    if owners()!=[payload['driver_pid']]:raise RuntimeError('serial ownership changed')
    driver=Path('/proc')/str(payload['driver_pid'])
    env=dict(x.decode().split('=',1) for x in (driver/'environ').read_bytes().split(b'\0') if b'=' in x)
    argv=[x.decode() for x in cmdline(payload['driver_pid'])]
    for item in payload['files']:
        path=Path(item['path'])
        if item['base_sha256'] is None:
            if path.exists():raise RuntimeError('new module already exists')
        else:
            if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest()!=item['base_sha256']:
                raise RuntimeError('base source differs')
            info=path.stat();data=path.read_bytes();(backup/path.name).write_bytes(data)
            journal.setdefault('original_metadata',{})[path.name]={'mode':stat.S_IMODE(info.st_mode),
                'uid':info.st_uid,'gid':info.st_gid,'sha256':item['base_sha256'],'path':str(path)}
        data=base64.b64decode(item['content'])
        if hashlib.sha256(data).hexdigest()!=item['candidate_sha256']:raise RuntimeError('candidate hash differs')
        compile(data,str(path),'exec')
    journal['stage']='backup_verified';save()
    # Suspend launch manager before its children; no implicit group-wide signal.
    for pid in payload['suspend_pids']:
        os.kill(pid,signal.SIGSTOP);journal['suspended_pids'].append(pid);save()
    journal['stage']='publishers_and_launch_suspended';save()
    os.kill(payload['driver_pid'],signal.SIGTERM)
    until=time.monotonic()+8
    while owners() and time.monotonic()<until:time.sleep(.05)
    if owners():raise RuntimeError('old serial owner still present; do not open another')
    journal['stage']='old_driver_stopped_serial_released';save()
    for item in payload['files']:
        path=Path(item['path']);temp=path.with_name(path.name+'.candidate_tmp')
        with temp.open('xb') as f:f.write(base64.b64decode(item['content']))
        info=journal.get('original_metadata',{}).get(path.name,{'mode':0o444,'uid':1000,'gid':1000})
        os.chmod(temp,info['mode']);os.chown(temp,info['uid'],info['gid']);os.replace(temp,path)
        if hashlib.sha256(path.read_bytes()).hexdigest()!=item['candidate_sha256']:raise RuntimeError('installed hash differs')
        journal['replaced_files'].append(str(path));save()
    journal['stage']='candidate_files_verified';save()
    argv += ['-p','diagnostic_readback:=true','-p','diagnostic_servo_id:=6']
    env['PYTHONDONTWRITEBYTECODE']='1'
    journal['candidate_argv']=argv;save()
    # Explicit root/user separation: no second Board until old serial fd gone.
    with (root/'diagnostic_driver.log').open('ab',buffering=0) as log:
        proc=subprocess.Popen(argv,cwd='/home/ubuntu',env=env,stdout=log,stderr=subprocess.STDOUT,
                              start_new_session=True,user=1000,group=1000)
    journal['new_pid']=proc.pid;journal['stage']='candidate_starting';save()
    time.sleep(3)
    if proc.poll() is not None:raise RuntimeError('diagnostic driver exited: '+str(proc.returncode))
    if owners()!=[proc.pid]:raise RuntimeError('unexpected serial ownership after start')
    journal['stage']='candidate_running_static_only_no_read_called';save()
    print(json.dumps({'stage':journal['stage'],'new_pid':proc.pid,'backup_dir':str(backup),
                      'serial_owners':owners(),'suspended_pids':journal['suspended_pids']}),flush=True)
except Exception as exc:
    journal['error']=f'{type(exc).__name__}: {exc}';journal['stage_on_failure']=journal['stage']
    journal['stage']='stopped_requires_inspection';save()
    raise
