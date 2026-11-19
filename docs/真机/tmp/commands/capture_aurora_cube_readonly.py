#!/usr/bin/env python3
"""Capture Aurora home RGB/cloud evidence, fetch and replay locally. No motion/IK.

No grid coordinate or desired object edge enters acquisition or geometry.
"""
from __future__ import annotations
import argparse
import base64
from datetime import datetime, timezone
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import subprocess
import tarfile

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--frames', type=int, default=10)
    args = parser.parse_args()
    if not 5 <= args.frames <= 30:
        parser.error('frames must be 5..30')
    if args.output_dir.exists():
        parser.error('refuse existing output directory')
    args.output_dir.mkdir(parents=True)
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    env = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
    ssh = ['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no',
           '-o','ConnectTimeout=10',ROBOT_SSH_TARGET]
    tag = 'aurora_static_' + datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    remote_dir = '/tmp/' + tag
    sampler = HERE/'sample_online_red_object_pose.py'
    geometry = HERE/'red_cube_geometry.py'
    script_lines = ['set -e', 'export ROS_DOMAIN_ID=100',
        'source /opt/ros/humble/setup.zsh',
        'source /home/ubuntu/ros2_ws/install/setup.zsh',
        'mkdir '+shlex.quote(remote_dir)]
    for source in (sampler, geometry):
        payload = base64.b64encode(source.read_bytes()).decode()
        script_lines.append('printf %s '+shlex.quote(payload)+' | base64 -d > '+
                            shlex.quote(remote_dir+'/'+source.name))
    script_lines += ['cd '+shlex.quote(remote_dir),
        f'python3 sample_online_red_object_pose.py --frames {args.frames} --timeout 60 '
        '--home-pulse-tolerance 2 --require-home-arm-state '
        '--raw-dir raw --cube-top-diagnostic --output pose.json']
    shell='docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc '+shlex.quote('\n'.join(script_lines))
    record={'schema':'aurora-static-cube-capture-v1','created_utc':datetime.now(timezone.utc).isoformat(),
        'source_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (sampler,geometry)},
        'servo_command_sent':False,'ik_called':False,'parameters_modified':False}
    try:
        result=subprocess.run(ssh+[shell],env=env,capture_output=True,text=True,timeout=110)
        (args.output_dir/'capture.log').write_text(result.stdout+'\n'+result.stderr)
        record['sampler_returncode']=result.returncode
        archive=subprocess.run(ssh+['docker exec ArmPiUltra tar -C '+shlex.quote(remote_dir)+' -czf - pose.json raw'],
                               env=env,capture_output=True,timeout=60)
        if archive.returncode:
            raise RuntimeError('capture archive unavailable: '+archive.stderr.decode(errors='replace')[-1000:])
        (args.output_dir/'raw.tar.gz').write_bytes(archive.stdout)
        record['archive_sha256']=hashlib.sha256(archive.stdout).hexdigest()
        with tarfile.open(fileobj=io.BytesIO(archive.stdout),mode='r:gz') as bundle:
            for member in bundle:
                relative=Path(member.name)
                if (relative.is_absolute() or '..' in relative.parts or
                    (member.name != 'pose.json' and relative.parts[0] != 'raw')):
                    raise ValueError('unexpected archive member')
                if member.isdir():
                    continue
                if not member.isfile():
                    raise ValueError('archive links/devices prohibited')
                content=bundle.extractfile(member)
                if content is None:
                    raise ValueError('missing file content')
                dest=args.output_dir/relative
                dest.parent.mkdir(parents=True,exist_ok=True)
                with dest.open('xb') as output:
                    output.write(content.read())
        pose=json.loads((args.output_dir/'pose.json').read_text())
        record['quality']=pose['quality']
        record['valid_frames']=pose['valid_frames']
        record['raw_frame_files']=len(list((args.output_dir/'raw').glob('*.npz')))
        record['arm_state']=pose['arm_state']
        record['status']='captured' if result.returncode == 0 else 'captured_but_quality_rejected'
    except Exception as exc:
        record['status']='capture_failed'
        record['error']=str(exc)
        raise
    finally:
        (args.output_dir/'capture_record.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(record,ensure_ascii=False,indent=2))
    return result.returncode


if __name__=='__main__':
    raise SystemExit(main())
