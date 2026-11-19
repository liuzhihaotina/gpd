"""One-shot read-only host process ancestry for observed /dev/rrc holder.

No device open, process signal, ROS, serial import, or module execution. Fixed
payload reads /proc metadata and hashes raw cmdlines; never returns arguments,
credentials or executable paths. Process ancestry is a snapshot, NOT respawn
control or authorization to stop processes.
"""
import json
import os
import shutil
import subprocess

from arm_visual_servo_external.remote.openssh_transport import (
    CONFIG, SSHPolicy, load_connection_config,
)

ANCESTRY_READ_ONLY = r'''
import hashlib,json,os,stat
from pathlib import Path

def read_process(pid,boot):
 p=Path('/proc')/str(pid)
 raw=(p/'stat').read_text()
 head,sep,tail=raw.rpartition(') ')
 if not sep or head.split(' (',1)[0]!=str(pid):raise ValueError('stat_invalid')
 fields=tail.split()
 if len(fields)<20 or fields[0] in ('Z','X','x'):raise ValueError('process_not_alive')
 parent=int(fields[1]);ticks=int(fields[19])
 argv=(p/'cmdline').read_bytes()
 if not argv or len(argv)>1048576:raise ValueError('argv_unreadable')
 exe=hashlib.sha256()
 with open(p/'exe','rb') as f:
  for block in iter(lambda:f.read(1048576),b''):exe.update(block)
 last=(p/'stat').read_text().rpartition(') ')[2].split()
 if int(last[19])!=ticks or (p/'cmdline').read_bytes()!=argv:
  raise ValueError('instance_changed')
 status=(p/'status').read_text()
 nspid=[]
 for line in status.splitlines():
  if line.startswith('NSpid:'):nspid=[int(x) for x in line.split()[1:]]
 cgroup=hashlib.sha256((p/'cgroup').read_bytes()).hexdigest()
 return {'pid':pid,'parent_pid':parent,'start_ticks':ticks,
  'boot_id':boot,'argv_sha256':hashlib.sha256(argv).hexdigest(),
  'exe_sha256':exe.hexdigest(),'cgroup_sha256':cgroup,'nspid':nspid,
  'loaded_module_attested':False}

try:
 boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
 dev=os.stat('/dev/rrc')
 if not boot or not stat.S_ISCHR(dev.st_mode):raise ValueError('device_missing_or_invalid')
 holders=[];gap_count=0;gap_types={}
 for name in os.listdir('/proc'):
  if not name.isdigit():continue
  try:
   for fd in os.listdir('/proc/'+name+'/fd'):
    if not fd.isdigit():continue
    try:
     info=os.stat('/proc/'+name+'/fd/'+fd)
     if stat.S_ISCHR(info.st_mode) and info.st_rdev==dev.st_rdev:
      holders.append((int(name),int(fd)))
    except (OSError,ValueError) as e:
     gap_count+=1;k='fd_'+type(e).__name__;gap_types[k]=gap_types.get(k,0)+1
  except (OSError,ValueError) as e:
   gap_count+=1;k='proc_'+type(e).__name__;gap_types[k]=gap_types.get(k,0)+1
 if len(holders)!=1:raise RuntimeError('original_owner_not_unique')
 pid,fd=holders[0]
 chain=[];seen=set()
 while pid>1 and pid not in seen and len(chain)<12:
  seen.add(pid)
  node=read_process(pid,boot)
  chain.append(node)
  pid=node['parent_pid']
 if pid in seen:gap_count+=1;gap_types['parent_loop']=1
 if pid>1 and len(chain)>=12:gap_count+=1;gap_types['parent_chain_truncated']=1
 dev2=os.stat('/dev/rrc')
 if (dev.st_dev,dev.st_ino,dev.st_rdev)!=(dev2.st_dev,dev2.st_ino,dev2.st_rdev):
  gap_count+=1;gap_types['device_changed']=1
 if Path('/proc/sys/kernel/random/boot_id').read_text().strip()!=boot:
  gap_count+=1;gap_types['boot_changed']=1
 row={'schema':'aurora-host-owner-ancestry-v1','status':'HOLD',
  'boot_id':boot,'observed_fd':fd,'owner_pid':chain[0]['pid'],
  'owner_chain':chain,'gap_count':gap_count,'gap_types':gap_types,
  'scan_complete':gap_count==0,'module_identity_attested':False,
  'respawn_control_proven':False,'serial_exclusivity_proven':False,
  'device_opened':False,'signals_sent':False,'hardware_queries':0,
  'execution_allowed':False}
except BaseException as e:
 row={'schema':'aurora-host-owner-ancestry-v1','status':'HOLD',
  'reason':'ancestry_observation_failed:'+type(e).__name__,
  'owner_chain':[],'scan_complete':False,'device_opened':False,
  'signals_sent':False,'hardware_queries':0,'execution_allowed':False}
print(json.dumps(row,sort_keys=True,separators=(',',':')))
'''


def probe_ancestry(*, config_path=CONFIG, policy=SSHPolicy(),
                   runner=subprocess.run, which=shutil.which):
    """Explicit one-shot root read-only SSH; never retry or authorize action."""
    policy.validate()
    if not which('ssh') or not which('sshpass'):
        return {'status':'HOLD','reason':'ssh_or_sshpass_unavailable',
                'execution_allowed':False}
    try:
        target,password=load_connection_config(config_path)
        argv=[which('sshpass'),'-e',which('ssh'),'-T',
              '-o','StrictHostKeyChecking=yes','-o','BatchMode=no',
              '-o',f'ConnectTimeout={policy.connect_timeout_s}',
              '-o','NumberOfPasswordPrompts=1',target,'sudo -n python3 -']
        result=runner(argv,input=ANCESTRY_READ_ONLY,text=True,
                      env=dict(os.environ,SSHPASS=password),capture_output=True,
                      timeout=policy.command_timeout_s,check=False)
        if result.returncode!=0:
            return {'status':'HOLD','reason':'ancestry_ssh_exit_'+str(result.returncode),
                    'execution_allowed':False}
        row=json.loads(result.stdout)
        if (not isinstance(row,dict) or row.get('schema')!='aurora-host-owner-ancestry-v1'
                or row.get('status')!='HOLD' or row.get('execution_allowed') is not False
                or row.get('device_opened') is not False
                or row.get('signals_sent') is not False
                or row.get('hardware_queries')!=0
                or not isinstance(row.get('owner_chain'),list)):
            raise ValueError('ancestry_provenance_invalid')
        return {**row,'remote_connected':True,'static_read_allowed':False}
    except subprocess.TimeoutExpired:
        return {'status':'HOLD','reason':'ancestry_ssh_timeout_no_retry',
                'execution_allowed':False}
    except (OSError,ValueError) as exc:
        return {'status':'HOLD','reason':'ancestry_probe_failed:'+type(exc).__name__,
                'execution_allowed':False}


__all__=['ANCESTRY_READ_ONLY','probe_ancestry']
