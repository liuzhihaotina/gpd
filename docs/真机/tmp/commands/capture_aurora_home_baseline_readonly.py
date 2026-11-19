#!/usr/bin/env python3
"""Capture exactly three Aurora home static windows; never publish motion.

Remote child is read-only bundle sampler. Every window is checked before
proceeding. Robot must already be home/open; this program never homes it.
"""
import argparse
import base64
from datetime import datetime,timezone
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import subprocess
import tarfile
import time

HERE=Path(__file__).resolve().parent
EXPECTED_HASH='15b374fddb09ce2dedb61a0f5571016db5ea42e2f353a82e87a99483815e5c46'


def unpack(content,destination):
    with tarfile.open(fileobj=io.BytesIO(content),mode='r:gz') as archive:
        for member in archive:
            name=Path(member.name)
            if name.is_absolute() or '..' in name.parts:
                raise ValueError('unsafe archive path')
            if member.isdir():continue
            if not member.isfile():raise ValueError('archive contains link/device')
            source=archive.extractfile(member)
            if source is None:raise ValueError('archive content missing')
            target=destination/name;target.parent.mkdir(parents=True,exist_ok=True)
            with target.open('xb') as output:output.write(source.read())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args()
    a.output_dir.mkdir(parents=True,exist_ok=False)
    from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
    from assess_aurora_return_session import load_bundle
    env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
    ssh=['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET]
    sampler=HERE/'capture_aurora_marker_home_bundle.py'
    tag='aurora_home_baseline_'+datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    remote='/tmp/'+tag
    preflight=r'''import json,rclpy,hashlib
from pathlib import Path
from rcl_interfaces.srv import GetParameters
path=Path('/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml')
h=hashlib.sha256(path.read_bytes()).hexdigest()
if h!='__EXPECTED_HASH__':raise RuntimeError('unexpected camera_info.yaml hash')
rclpy.init();n=rclpy.create_node('aurora_static_parameter_check')
try:
 c=n.create_client(GetParameters,'/aurora/aurora/get_parameters')
 if not c.wait_for_service(timeout_sec=8):raise RuntimeError('Aurora params unavailable')
 req=GetParameters.Request();req.names=['align_mode','threshold_size','depth_correction']
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=8)
 if not f.done() or f.result() is None:raise RuntimeError('Aurora params timeout')
 v=f.result().values
 if len(v)!=3 or v[0].type!=1 or not v[0].bool_value or v[1].type!=2 or v[1].integer_value!=110 or v[2].type!=1 or not v[2].bool_value:raise RuntimeError('Aurora parameter scope mismatch')
 print(json.dumps({'camera_config_sha256':h,'align_mode':True,'threshold_size':110,'depth_correction':True,'servo_command_sent':False}),flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''.replace('__EXPECTED_HASH__',EXPECTED_HASH)
    prefix='export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;'
    def execute(shell,timeout=100):
        return subprocess.run(ssh+['docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc '+shlex.quote(prefix+shell)],env=env,capture_output=True,text=True,timeout=timeout)
    record={'schema':'aurora-home-three-static-windows-v1','created_utc':datetime.now(timezone.utc).isoformat(),
        'sampler_sha256':hashlib.sha256(sampler.read_bytes()).hexdigest(),'servo_command_sent':False,
        'windows':[],'status':'prepared'}
    try:
        encoded=base64.b64encode(preflight.encode()).decode()
        init=execute('set -e; python3 -c '+shlex.quote('import base64;exec(base64.b64decode('+repr(encoded)+'))')+
                     ';mkdir '+shlex.quote(remote)+';printf %s '+shlex.quote(base64.b64encode(sampler.read_bytes()).decode())+
                     ' | base64 -d > '+shlex.quote(remote+'/sampler.py'))
        (a.output_dir/'preflight.log').write_text(init.stdout+'\n'+init.stderr)
        if init.returncode:raise RuntimeError('camera parameter/hash preflight failed; inspect preflight.log')
        for index,gap in enumerate((0,10,20)):
            if gap:time.sleep(gap)
            name=f'window_{index:02d}';start=time.monotonic()
            result=execute('python3 '+shlex.quote(remote+'/sampler.py')+' --output-dir '+
                shlex.quote(remote+'/'+name)+' --frames 10 --settle-seconds 10 --pulse-tolerance 2 '+
                '--expected-pulses 500 600 825 110 500 300',timeout=100)
            (a.output_dir/(name+'.log')).write_text(result.stdout+'\n'+result.stderr)
            archive=subprocess.run(ssh+['docker exec ArmPiUltra tar -C '+shlex.quote(remote)+' -czf - '+name],
                                   env=env,capture_output=True,timeout=45)
            if archive.returncode:raise RuntimeError('archive fetch failed')
            (a.output_dir/(name+'.tar.gz')).write_bytes(archive.stdout)
            unpack(archive.stdout,a.output_dir)
            entry={'name':name,'sampler_returncode':result.returncode,
                'archive_sha256':hashlib.sha256(archive.stdout).hexdigest(),
                'requested_minimum_gap_before_s':gap,'elapsed_capture_fetch_s':time.monotonic()-start}
            record['windows'].append(entry)
            if result.returncode:raise RuntimeError(name+' rejected; no further windows')
            report=load_bundle(a.output_dir/name)
            if report['camera_config_sha256']!=EXPECTED_HASH:
                raise RuntimeError('camera configuration changed; stop')
            # Also catches invalid intrinsic values for the first bundle.
            signature=json.dumps({k:report['frames'][0]['camera_info'][k] for k in ('width','height','K','D','distortion_model')},sort_keys=True)
            if index and signature!=record['intrinsic_signature']:
                raise RuntimeError('intrinsics changed across windows')
            record['intrinsic_signature']=signature
            entry.update(quality=report['quality'],settle_feedback_observed_s=report['settle_feedback_observed_s'])
            print(name,'accepted:10 frames; settle',round(report['settle_feedback_observed_s'],3),'s',flush=True)
        record['status']='captured_three_windows_no_motion'
    except Exception as exc:
        record['status']='stopped_no_motion';record['error']=str(exc)
        raise
    finally:
        (a.output_dir/'capture_session.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    print('SESSION',a.output_dir,flush=True)


if __name__=='__main__':
    main()
