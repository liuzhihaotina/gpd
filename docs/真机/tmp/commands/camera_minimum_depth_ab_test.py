#!/usr/bin/env python3
"""Camera-only single-parameter A/B/A diagnostic; restore original launch on exit."""
import argparse
import base64
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--parameter', choices=('minimum_filter_depth_value', 'threshold_size'),
                    default='minimum_filter_depth_value')
    args = ap.parse_args()
    parameter = args.parameter
    standard, trial = (150, 100) if parameter == 'minimum_filter_depth_value' else (110, 30)
    name = parameter + '_ab_' + time.strftime('%Y%m%d_%H%M%S')
    remote_dir = '/tmp/' + name
    local_dir = HERE.parent / 'data' / name
    local_dir.mkdir(exist_ok=False)
    files = ('diagnose_depth_height_unconstrained.py', 'sample_online_red_object_pose.py')
    upload = '\n'.join(
        f'printf %s {shlex.quote(base64.b64encode((HERE / f).read_bytes()).decode())}'
        f' | base64 -d > {shlex.quote(remote_dir + "/" + f)}' for f in files)
    remote_script = r'''
set -e
set -o pipefail
export ROS_DOMAIN_ID=100
export need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source /opt/ros/humble/setup.zsh
source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
TASK_DIR=__DIR__
TEST_PARAMETER=__PARAMETER__
STANDARD_VALUE=__STANDARD__
TRIAL_VALUE=__TRIAL__
mkdir -p "$TASK_DIR"
__UPLOAD__
CAMERA_PID=''
RESTORED=1
stop_test_camera() {
 if [[ -n "$CAMERA_PID" ]]; then
  kill -TERM -- "-$CAMERA_PID" 2>/dev/null || true
  sleep 3
  wait "$CAMERA_PID" 2>/dev/null || true
  CAMERA_PID=''
 fi
}
wait_camera() {
 local expected="$1" start=$SECONDS
 while (( SECONDS-start < 60 )); do
  if timeout 5 ros2 topic echo /depth_cam/depth/image_raw --once >/dev/null 2>&1; then
   local value=$(timeout 8 ros2 param get /aurora/aurora "$TEST_PARAMETER" | awk '{print $NF}')
   [[ "$value" == "$expected" ]] && return 0
  fi
 done
 return 1
}
restore() {
 local rc=$?
 if (( RESTORED == 0 )); then
  stop_test_camera
  setsid ros2 launch peripherals depth_camera.launch.py > "$TASK_DIR/restore_camera.log" 2>&1 &
  CAMERA_PID=$!
  if wait_camera "$STANDARD_VALUE"; then
   RESTORED=1
   print "RESTORED $TEST_PARAMETER=$STANDARD_VALUE"
   disown "$CAMERA_PID" 2>/dev/null || true
  else
   print -u2 'RESTORE FAILED: inspect camera before further work'
  fi
 fi
 return $rc
}
trap restore EXIT
SDK_PGID=$(ps -eo pgid=,args= | awk '/ros2 launch sdk armpi_ultra.launch.py/ && !/awk/ {print $1; exit}')
CAM_PGID=$(ps -eo pgid=,args= | awk '/\/opt\/ros\/humble\/bin\/ros2 launch peripherals depth_camera.launch.py$/ && !/awk/ {print $1; exit}')
[[ -n "$SDK_PGID" && -n "$CAM_PGID" && "$SDK_PGID" != "$CAM_PGID" ]] || exit 11
print "Camera-only test; SDK PGID=$SDK_PGID camera PGID=$CAM_PGID"
timeout 15 ros2 param dump /aurora/aurora > "$TASK_DIR/initial_params.yaml"
python3 - "$TASK_DIR/initial_params.yaml" <<'CHECK'
import sys,yaml
p=yaml.safe_load(open(sys.argv[1]))['/aurora/aurora']['ros__parameters']
assert p['minimum_filter_depth_value']==150
assert p['align_mode'] and p['depth_correction'] and p['threshold_size']==110
CHECK
python3 "$TASK_DIR/diagnose_depth_height_unconstrained.py" --frames 6 --output-dir "$TASK_DIR/A_standard"
python3 - "$TASK_DIR/test.launch.py" "$TEST_PARAMETER" "$STANDARD_VALUE" "$TRIAL_VALUE" <<'LAUNCH'
from pathlib import Path
import sys
s=Path('/home/ubuntu/ros2_ws/src/peripherals/launch/include/aurora930.launch.py').read_text()
a=f"LaunchConfiguration('{sys.argv[2]}', default={sys.argv[3]})"
b=f"LaunchConfiguration('{sys.argv[2]}', default={sys.argv[4]})"
assert s.count(a)==1
Path(sys.argv[1]).write_text(s.replace(a,b))
LAUNCH
RESTORED=0
kill -TERM -- "-$CAM_PGID" 2>/dev/null || true
sleep 4
setsid ros2 launch "$TASK_DIR/test.launch.py" > "$TASK_DIR/B_camera.log" 2>&1 &
CAMERA_PID=$!
wait_camera "$TRIAL_VALUE"
print "B: $TEST_PARAMETER=$TRIAL_VALUE"
timeout 15 ros2 param dump /aurora/aurora > "$TASK_DIR/B_params.yaml"
python3 "$TASK_DIR/diagnose_depth_height_unconstrained.py" --frames 6 --output-dir "$TASK_DIR/B_trial"
restore
timeout 15 ros2 param dump /aurora/aurora > "$TASK_DIR/restored_params.yaml"
python3 "$TASK_DIR/diagnose_depth_height_unconstrained.py" --frames 6 --output-dir "$TASK_DIR/A_restored"
print 'DONE: no servo commands; camera restored'
'''.replace('__DIR__', shlex.quote(remote_dir)).replace('__UPLOAD__', upload)
    remote_script = (remote_script.replace('__PARAMETER__', shlex.quote(parameter))
                     .replace('__STANDARD__', str(standard)).replace('__TRIAL__', str(trial)))
    env = os.environ.copy()
    env['SSHPASS'] = ARM_SSH_PASSWORD
    prefix = ['sshpass', '-e', 'ssh', '-T', '-o', 'ConnectTimeout=10',
              '-o', 'StrictHostKeyChecking=no', ROBOT_SSH_TARGET]
    # Capture text and archive separately: never mix logs with binary tar.
    cmd = prefix + ['docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc ' + shlex.quote(remote_script)]
    print('OUTPUT', local_dir, flush=True)
    rc = subprocess.run(cmd, env=env, check=False).returncode
    fetch = prefix + ['docker exec ArmPiUltra tar czf - -C /tmp ' + shlex.quote(name)]
    archive = local_dir / 'remote_results.tar.gz'
    with archive.open('wb') as stream:
        fetched = subprocess.run(fetch, env=env, stdout=stream, check=False).returncode
    if fetched == 0:
        import tarfile
        with tarfile.open(archive) as tar:
            tar.extractall(local_dir)
    print('RETURN', rc, 'FETCH', fetched, 'OUTPUT', local_dir, flush=True)
    return rc or fetched


if __name__ == '__main__':
    raise SystemExit(main())
