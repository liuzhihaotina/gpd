"""Single-shot, read-only observation of robot HOST /proc and /dev/rrc.

Not a handover launcher. Imports do not connect. `probe_host()` explicitly
connects using only command_config.ROBOT_SSH_TARGET and its configured SSH
credential. Strict host-key checking; never outputs target, password or raw
cmdline. Remote executes fixed Python source via stdin (no file install); it
only stats the device and scans visible process fds. No SDK/ROS/serial imports,
open of device, signals, control writes, or process state changes.
"""
import json
import os
import shutil
import subprocess

from arm_visual_servo_external.remote.openssh_transport import (
    CONFIG, SSHPolicy, SSHTransportError, load_connection_config,
)

# Remote stdout is JSON only. No values from user input are interpolated here.
HOST_READ_ONLY = r'''
import hashlib, json, os, stat
from pathlib import Path

def digest_file(path):
    h=hashlib.sha256()
    with open(path,'rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def process(pid, boot):
    root=Path('/proc')/str(pid)
    first=(root/'stat').read_text()
    head,sep,tail=first.rpartition(') ')
    if not sep or head.split(' (',1)[0]!=str(pid):raise ValueError('stat_invalid')
    fields=tail.split()
    if len(fields)<20 or fields[0] in ('Z','X','x'):raise ValueError('process_not_alive')
    ticks=int(fields[19])
    argv=(root/'cmdline').read_bytes()
    if not argv or len(argv)>1048576:raise ValueError('argv_invalid')
    exe=digest_file(root/'exe')
    last=(root/'stat').read_text().rpartition(') ')[2].split()
    if int(last[19])!=ticks or (root/'cmdline').read_bytes()!=argv:
        raise ValueError('process_changed')
    return {'pid':pid,'boot_id':boot,'start_ticks':ticks,
            'argv_sha256':hashlib.sha256(argv).hexdigest(),
            'exe_sha256':exe,'module_sha256':None,
            'loaded_module_attested':False}

def scan(device,boot):
    owners=[];gaps=[];gap_count=0
    for name in os.listdir('/proc'):
        if not name.isdigit():continue
        fd_dir='/proc/'+name+'/fd'
        try:
            for fd_name in os.listdir(fd_dir):
                if not fd_name.isdigit():continue
                try:
                    info=os.stat(fd_dir+'/'+fd_name)
                    if stat.S_ISCHR(info.st_mode) and info.st_rdev==device.st_rdev:
                        owners.append({'fd':int(fd_name),**process(int(name),boot)})
                except (OSError,ValueError,IndexError) as exc:
                    gap_count+=1
                    if len(gaps)<24:gaps.append('fd_gap:'+type(exc).__name__)
        except (OSError,ValueError) as exc:
            gap_count+=1
            if len(gaps)<24:gaps.append('proc_gap:'+type(exc).__name__)
    return owners,gaps,gap_count

try:
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    target=os.stat('/dev/rrc')  # stat only; DOES NOT open target
    if not boot or not stat.S_ISCHR(target.st_mode):
        raise RuntimeError('target_or_boot_invalid')
    owners,gaps,gap_count=scan(target,boot)
    after=os.stat('/dev/rrc')
    if (after.st_dev,after.st_ino,after.st_rdev)!=(target.st_dev,target.st_ino,target.st_rdev):
        gaps.append('device_changed_during_scan');gap_count+=1
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip()!=boot:
        gaps.append('boot_changed_during_scan');gap_count+=1
    out={'schema':'aurora-host-rrc-observation-v1','boot_id':boot,
         'scan_scope':'host_visible_proc_only','scan_complete':gap_count==0,
         'gap_count':gap_count,'gap_examples':gaps,
         'owners':sorted(owners,key=lambda o:(o['pid'],o['fd'])),
         'device_rdev':target.st_rdev,
         'module_identity_attested':False,'serial_exclusivity_proven':False,
         'observation_is_atomic':False,'future_exclusivity_proven':False,
         'signals_sent':False,'device_opened':False,'hardware_queries':0,
         'motion_sent':False,'execution_allowed':False,'status':'HOLD'}
except BaseException as exc:
    out={'schema':'aurora-host-rrc-observation-v1','status':'HOLD',
         'reason':'host_observation_failed:'+type(exc).__name__,
         'scan_complete':False,'owners':[], 'signals_sent':False,
         'device_opened':False,'hardware_queries':0,'motion_sent':False,
         'execution_allowed':False}
print(json.dumps(out,sort_keys=True,separators=(',',':')))
'''


def probe_host(*, config_path=CONFIG, policy=SSHPolicy(), runner=subprocess.run,
               which=shutil.which, sudo_read_only=False):
    """Explicit read-only SSH attempt; failures return HOLD without retry.

    sudo_read_only only changes fixed remote interpreter to `sudo -n python3 -`;
    it never changes probe payload or grants serial-open permission.
    """
    if type(sudo_read_only) is not bool:
        raise ValueError('boolean_sudo_read_only_required')
    policy.validate()
    if not which('ssh') or not which('sshpass'):
        return {'status':'HOLD','reason':'ssh_or_sshpass_unavailable',
                'remote_connected':False,'execution_allowed':False}
    try:
        target,password=load_connection_config(config_path)
        env=dict(os.environ,SSHPASS=password)
        remote_command='sudo -n python3 -' if sudo_read_only else 'python3 -'
        argv=[which('sshpass'),'-e',which('ssh'),'-T',
              '-o','StrictHostKeyChecking=yes','-o','BatchMode=no',
              '-o',f'ConnectTimeout={policy.connect_timeout_s}',
              '-o','NumberOfPasswordPrompts=1',target,remote_command]
        result=runner(argv,input=HOST_READ_ONLY,text=True,env=env,
                      capture_output=True,timeout=policy.command_timeout_s,
                      check=False)
        if result.returncode!=0:
            return {'status':'HOLD','reason':'ssh_or_probe_exit_'+str(result.returncode),
                    'remote_connected':False,'execution_allowed':False}
        row=json.loads(result.stdout)
        if (not isinstance(row,dict) or row.get('schema')!='aurora-host-rrc-observation-v1'
                or row.get('status')!='HOLD' or row.get('execution_allowed') is not False
                or row.get('scan_scope')!='host_visible_proc_only'
                or type(row.get('scan_complete')) is not bool
                or type(row.get('gap_count')) is not int or row['gap_count'] < 0
                or not isinstance(row.get('owners'),list)
                or row.get('signals_sent') is not False
                or row.get('device_opened') is not False
                or row.get('hardware_queries') != 0
                or row.get('motion_sent') is not False
                or row.get('module_identity_attested') is not False
                or row.get('serial_exclusivity_proven') is not False
                or row.get('observation_is_atomic') is not False
                or row.get('future_exclusivity_proven') is not False):
            raise ValueError('remote_observation_invalid')
        # SSH returned structured output, not an exclusive-owner proof.
        return {**row, 'remote_connected': True, 'hardware_io_allowed': False,
                'probe_requested_sudo_read_only': sudo_read_only}
    except subprocess.TimeoutExpired:
        return {'status':'HOLD','reason':'ssh_probe_timeout_no_retry',
                'remote_connected':False,'execution_allowed':False}
    except (OSError,ValueError,SSHTransportError,json.JSONDecodeError) as exc:
        return {'status':'HOLD','reason':'ssh_probe_failed:'+type(exc).__name__,
                'remote_connected':False,'execution_allowed':False}


__all__=['probe_host','HOST_READ_ONLY']
