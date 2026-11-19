"""Offline fake SSH/Unix-socket static-read chain acceptance artifact.

No robot, device, production process or network access. Output directory
must not exist. All results carry synthetic provenance.
"""
import argparse
import json
from pathlib import Path
import tempfile

from arm_visual_servo_external.tools.fake.fake_remote_control_chain import run_fake_chain


def run(output_dir):
    root=Path(output_dir)
    root.mkdir(mode=0o700,parents=True,exist_ok=False)
    scenarios={'normal':{},'read_timeout':{'fail_id':6},
               'fd_scan_gap':{'scan_gap':True},
               'close_evidence_gap':{'close_gap':True}}
    result={'schema':'aurora-fake-remote-static-chain-v1',
            'robot_contacted':False,'ssh_executable_launched':False,
            'physical_serial_opened':False,'hardware_read':False,
            'motion_sent':False,'scenarios':{}}
    for name,options in scenarios.items():
        # AF_UNIX sun_path is typically limited to 107 pathname bytes.
        # Artifact destination can be much longer than a local fake socket.
        # Keep synthetic bus/socket in a short temporary directory and put
        # only outcome evidence at the requested destination.
        with tempfile.TemporaryDirectory(prefix='aurora-fake-') as directory:
            row=run_fake_chain(Path(directory)/'s',**options)
        result['scenarios'][name]={
            'status':row['status'],'fault':row['fault'],
            'queries':row['queries'],'fake_ssh_commands':row['fake_ssh_commands'],
            'control_phase':row['control_phase'],
            'control_fault':row['control_fault'],
            'close_verified':row['close_verified'],
            'owner_exited':row['owner_exited'],
            'ssh_executable_launched':row['ssh_executable_launched'],
        }
    normal=result['scenarios']['normal']
    timeout=result['scenarios']['read_timeout']
    gap=result['scenarios']['fd_scan_gap']
    close_gap=result['scenarios']['close_evidence_gap']
    result['accepted_fake_only']=(
        normal['status']=='FAKE_REMOTE_STATIC_CHAIN_PASSED'
        and normal['queries']==[6,5,4,3,2,1]
        and normal['close_verified'] and normal['owner_exited']
        and timeout['status']=='HOLD' and timeout['queries']==[6]
        and timeout['close_verified'] and timeout['owner_exited']
        and gap['status']=='HOLD' and gap['queries']==[]
        and not gap['close_verified']
        and close_gap['status']=='HOLD' and close_gap['queries']==[6,5,4,3,2,1]
        and not close_gap['close_verified'] and close_gap['owner_exited'])
    result['real_hardware_acceptance']=False
    (root/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args()
    print(json.dumps(run(args.output_dir),indent=2,ensure_ascii=False))
