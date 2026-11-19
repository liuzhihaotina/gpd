#!/usr/bin/env python3
"""Authorized installed-v4 static-mode restart; no module replacement or reads.

Container-local script. Identity/hash preflight before signals. On failure,
record state and stop; never auto-resume upper controllers or retry startup.
"""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

root = Path(__file__).resolve().parent
config = json.loads((root/'config.json').read_text())
journal = {'stage':'preflight', 'suspended_pids':[], 'new_pid':None,
           'files_modified':False, 'arm_motion_requested':False}


def save():
    tmp=root/'journal.tmp'
    tmp.write_text(json.dumps(journal,indent=2)+'\n')
    os.replace(tmp,root/'journal.json')


def argv(pid):
    return [v.decode() for v in (Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0') if v]


def owners():
    found=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit(): continue
        try:
            for fd in (proc/'fd').iterdir():
                if os.path.realpath(fd)==os.path.realpath('/dev/rrc'):
                    found.append(int(proc.name)); break
        except OSError: pass
    return sorted(set(found))


try:
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip()!=config['boot_id']:
        raise RuntimeError('boot changed; no signals')
    for proc in config['processes']:
        if argv(proc['pid'])!=proc['argv']:
            raise RuntimeError('process identity changed; no signals')
    if owners()!=[config['driver_pid']]:
        raise RuntimeError('serial owner mismatch; no signals')
    for name,digest in config['file_hashes'].items():
        p=Path(config['package'])/name
        if p.is_symlink() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('v4 module changed; no signals')
    driver=Path('/proc')/str(config['driver_pid'])
    env=dict(v.decode().split('=',1) for v in (driver/'environ').read_bytes().split(b'\0') if b'=' in v)
    if env.get('ROS_DOMAIN_ID')!='100': raise RuntimeError('domain mismatch')
    old_argv=argv(config['driver_pid'])
    # config obtained from the current boot, before any stop operation.
    journal['original_driver_argv']=old_argv
    journal['original_driver_pid']=config['driver_pid']
    journal['boot_id']=config['boot_id']
    journal['stage']='preflight_passed';save()
    for pid in config['suspend_pids']:
        os.kill(pid,signal.SIGSTOP)
        journal['suspended_pids'].append(pid);save()
        status=(Path('/proc')/str(pid)/'status').read_text()
        if 'T (stopped)' not in status:
            # Signal delivery can take a scheduling turn; no motion commands.
            end=time.monotonic()+2
            while 'T (stopped)' not in status and time.monotonic()<end:
                time.sleep(.02);status=(Path('/proc')/str(pid)/'status').read_text()
            if 'T (stopped)' not in status: raise RuntimeError('process failed to stop')
    journal['stage']='upper_publishers_and_launch_suspended';save()
    os.kill(config['driver_pid'],signal.SIGTERM)
    end=time.monotonic()+8
    while time.monotonic()<end:
        p=Path('/proc')/str(config['driver_pid'])
        exited=not p.exists() or 'Z (zombie)' in (p/'status').read_text()
        if not owners() and exited: break
        time.sleep(.05)
    else: raise RuntimeError('prior driver has not exited; no replacement started')
    journal['stage']='old_driver_exited_serial_released';save()
    new_argv=old_argv+['-p','diagnostic_readback:=true','-p','diagnostic_servo_id:=6']
    env['PYTHONDONTWRITEBYTECODE']='1'
    journal['candidate_argv']=new_argv;save()
    with (root/'driver.log').open('ab',buffering=0) as log:
        child=subprocess.Popen(new_argv,cwd='/home/ubuntu',env=env,stdout=log,stderr=subprocess.STDOUT,
                               start_new_session=True,user=1000,group=1000)
    journal['new_pid']=child.pid;journal['stage']='diagnostic_starting';save()
    time.sleep(3)
    if child.poll() is not None: raise RuntimeError('diagnostic process exited: '+str(child.returncode))
    if owners()!=[child.pid]: raise RuntimeError('new serial ownership mismatch')
    for pid in config['suspend_pids']:
        if 'T (stopped)' not in (Path('/proc')/str(pid)/'status').read_text():
            raise RuntimeError('upper process unexpectedly resumed')
    journal['stage']='installed_v4_static_running_no_read_called';save()
    print(json.dumps({'stage':journal['stage'],'driver_pid':child.pid,
                      'suspended_pids':journal['suspended_pids'],'serial_owners':owners(),
                      'runtime_module_files_modified':False}),flush=True)
except Exception as exc:
    journal['failure_stage']=journal['stage'];journal['stage']='stopped_requires_inspection'
    journal['error']=str(exc);save();raise
