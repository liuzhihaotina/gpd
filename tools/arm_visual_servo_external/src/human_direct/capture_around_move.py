#!/usr/bin/env python3
"""Capture red-block RGB before/after one arm move, with arm state around it.

Runs capture_red_block_rgb.py inside the robot container (camera lives there),
reads all six servo hardware pulses before/after via /ros_robot_controller/
bus_servo/get_state, optionally runs servo_delta_move.py on the host, then
writes one evidence directory under data/:

  visual_move_<utc>[_tag]/
    before/{raw_rgb.png,annotated.png,result.json}
    after/{raw_rgb.png,annotated.png,result.json}
    arm_before.json arm_after.json move.json summary.json MANIFEST.json

Camera pixels are image coordinates, not grasp geometry. Servo readback is
position, not contact force. Movement still needs --yes (or --dry-run /
--no-move).
"""
import argparse
import hashlib
import json
import shlex
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
from io import BytesIO
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAPTURE = HERE / 'capture_red_block_rgb.py'
MOVE = HERE / 'servo_delta_move.py'
DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
DEFAULT_CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')
CONTAINER = 'ArmPiUltra'
REMOTE_USER = 'ubuntu'

PROBE = r'''
import json, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
from servo_controller_msgs.msg import ServoStateList

row = {'schema': 'arm_state_probe_v1', 'hardware': {}, 'cache': {},
       'hw_elapsed_s': None, 'hw_error': None,
       'heartbeat_elapsed_s': None, 'heartbeat_replied': False,
       'hardware_query_sent': False, 'motion_sent': False}
rclpy.init()
node = Node('arm_state_probe')
cache = {}
node.create_subscription(ServoStateList, '/controller_manager/servo_states',
    lambda m: [cache.__setitem__(int(s.id), int(s.position)) for s in m.servo_state], 10)
for _ in range(10):
    rclpy.spin_once(node, timeout_sec=0.05)
row['cache'] = {k: cache[k] for k in sorted(cache)}

hb = node.create_client(GetParameters, '/ros_robot_controller/get_parameters')
if hb.wait_for_service(timeout_sec=3):
    req = GetParameters.Request(); req.names = ['diagnostic_readback']
    t = time.monotonic(); fut = hb.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3)
    row['heartbeat_elapsed_s'] = round(time.monotonic() - t, 4)
    row['heartbeat_replied'] = bool(fut.done() and fut.result() is not None)

cli = node.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
if cli.wait_for_service(timeout_sec=3):
    req = GetBusServoState.Request()
    for sid in range(1, 7):
        c = GetBusServoCmd(); c.id = sid; c.get_position = 1; req.cmd.append(c)
    t = time.monotonic()
    row['hardware_query_sent'] = True
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2)
    row['hw_elapsed_s'] = round(time.monotonic() - t, 4)
    if not fut.done() or fut.result() is None:
        row['hw_error'] = 'timeout'
    else:
        res = fut.result()
        for index, sid in enumerate(range(1, 7)):
            positions = []
            try:
                positions = list(res.state[index].position)
            except (AttributeError, IndexError, TypeError):
                positions = []
            row['hardware'][sid] = positions[0] if positions else None
else:
    row['hw_error'] = 'service_unavailable'
print('RESULT ' + json.dumps(row, ensure_ascii=False))
node.destroy_node(); rclpy.shutdown()
'''

DEPTH_PROBE = r"""
import json, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
cx, cy, box = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
rclpy.init(); node = Node('depth_sample')
frames = []
node.create_subscription(Image, '/depth_cam/depth/image_raw',
                         lambda m: frames.append(m), qos_profile_sensor_data)
end = time.monotonic() + 6
while time.monotonic() < end and not frames:
    rclpy.spin_once(node, timeout_sec=0.2)
out = {'schema': 'depth_sample_v1', 'center_xy_px': [cx, cy], 'box': box}
if frames:
    m = frames[0]
    dt = np.dtype('>u2' if m.is_bigendian else '<u2')
    a = np.frombuffer(bytes(m.data), dtype=dt).reshape(m.height, m.step // 2)[:, :m.width]
    patch = a[max(0, cy - box):cy + box + 1, max(0, cx - box):cx + box + 1].astype(np.int64)
    vals = patch[patch > 0]
    valid_all = a[a > 0]
    out.update({'encoding': m.encoding, 'valid_pixels': int(vals.size),
                'median_mm': int(np.median(vals)) if vals.size else None,
                'min_mm': int(vals.min()) if vals.size else None,
                'max_mm': int(vals.max()) if vals.size else None,
                'frame_valid_frac': round(float((a > 0).mean()), 4),
                'frame_median_mm': int(np.median(valid_all)) if valid_all.size else None})
else:
    out['error'] = 'no_depth_frame'
print('RESULT ' + json.dumps(out))
node.destroy_node(); rclpy.shutdown()
"""


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_target(config_path=DEFAULT_CONFIG):
    host = '192.168.43.185'
    user = 'pi'
    password = 'raspberrypi'
    path = Path(config_path)
    if path.is_file():
        import importlib.util
        spec = importlib.util.spec_from_file_location('capture_around_cfg', path)
        if spec and spec.loader:
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            target = getattr(module, 'ROBOT_SSH_TARGET', None)
            if isinstance(target, str) and '@' in target:
                user, host = target.split('@', 1)
            password = getattr(module, 'ARM_SSH_PASSWORD', password) or password
    return f'{user}@{host}', password


def ssh_run(target, password, remote, *, stdin=None, timeout=90):
    if not shutil.which('sshpass') or not shutil.which('ssh'):
        raise RuntimeError('ssh_or_sshpass_missing')
    argv = [shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
            '-o', 'StrictHostKeyChecking=accept-new', '-o', 'BatchMode=no',
            '-o', 'ConnectTimeout=10', '-o', 'NumberOfPasswordPrompts=1',
            target, remote]
    env = dict(__import__('os').environ, SSHPASS=password)
    result = subprocess.run(argv, input=stdin, env=env, timeout=timeout,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return result.returncode, result.stdout, result.stderr


def upload(target, password, local_path, remote_path):
    data = Path(local_path).read_bytes()
    rc, out, err = ssh_run(
        target, password,
        f"docker exec -i -u {REMOTE_USER} {CONTAINER} bash -c 'cat > {shlex.quote(remote_path)}'",
        stdin=data, timeout=60)
    if rc != 0:
        raise RuntimeError('upload_failed:%s:%s' % (remote_path, err.decode('utf-8', 'replace')[-300:]))


def container_exec(target, password, script, timeout=90):
    inner = ('export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-100}; set +u; '
             'source /opt/ros/humble/setup.zsh >/dev/null 2>&1; '
             'source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; ' + script)
    rc, out, err = ssh_run(
        target, password,
        f'docker exec -u {REMOTE_USER} -w /home/ubuntu {CONTAINER} /bin/zsh -lc '
        + shlex.quote(inner), timeout=timeout)
    return rc, out.decode('utf-8', 'replace'), err.decode('utf-8', 'replace')


def copy_dir_out(target, password, remote_dir, local_dir, timeout=90):
    rc, out, err = ssh_run(
        target, password,
        f"docker exec -u {REMOTE_USER} {CONTAINER} bash -c 'tar -C {shlex.quote(remote_dir)} -cf - .'",
        timeout=timeout)
    if rc != 0:
        raise RuntimeError('copy_out_failed:%s' % err.decode('utf-8', 'replace')[-300:])
    local_dir = Path(local_dir)
    local_dir.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=BytesIO(out), mode='r:') as tar:
        for member in tar.getmembers():
            name = Path(member.name).name
            if not name or member.isdir():
                continue
            if not (member.isfile()):
                continue
            handle = tar.extractfile(member)
            if handle is None:
                continue
            (local_dir / name).write_bytes(handle.read())
    return sorted(p.name for p in local_dir.iterdir() if p.is_file())


def sample_depth(target, password, cx, cy, boxes=(6, 12, 20, 30)):
    """Median depth around a pixel; widen the window when depth has holes."""
    if cx is None or cy is None:
        return {'error': 'no_center'}
    last = {'error': 'no_result'}
    for box in boxes:
        rc, out, err = container_exec(
            target, password,
            'python3 /tmp/depth_sample.py %d %d %d' % (int(cx), int(cy), int(box)),
            timeout=20)
        row = None
        for line in out.splitlines():
            if line.startswith('RESULT '):
                row = json.loads(line[len('RESULT '):])
                break
        if row is None:
            last = {'error': 'no_result', 'rc': rc,
                    'console_tail': (out + err).splitlines()[-4:]}
            continue
        if row.get('median_mm') is not None:
            row['box_used'] = box
            return row
        if row.get('frame_median_mm') is not None:
            row['median_mm'] = row['frame_median_mm']
            row['box_used'] = box
            row['depth_source'] = 'frame_median_fallback_local_hole'
            return row
        last = row
    return last


def probe_arm(target, password, run_dir, phase):
    rc, out, err = container_exec(target, password, 'python3 /tmp/servo_arm_probe.py', timeout=30)
    row = None
    for line in out.splitlines():
        if line.startswith('RESULT '):
            row = json.loads(line[len('RESULT '):])
    payload = {'phase': phase, 'rc': rc, 'result': row,
               'console_tail': [x for x in (out + err).splitlines() if x][-5:]}
    (run_dir / ('arm_%s.json' % phase)).write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n')
    return payload


def capture(target, password, run_id, phase, run_dir, timeout_s):
    remote_dir = f'/tmp/{run_id}_{phase}'
    rc, out, err = container_exec(
        target, password,
        f'rm -rf {remote_dir}; python3 /tmp/capture_red_block_rgb.py '
        f'--output-dir {remote_dir} --timeout {timeout_s}', timeout=timeout_s + 30)
    local_dir = run_dir / phase
    try:
        files = copy_dir_out(target, password, remote_dir, local_dir)
    except RuntimeError as exc:
        files = []
        err = (err + '\n' + str(exc))[-1000:]
    result = None
    if (local_dir / 'result.json').is_file():
        result = json.loads((local_dir / 'result.json').read_text())
    payload = {'phase': phase, 'rc': rc, 'files': files,
               'status': (result or {}).get('detection', {}).get('status'),
               'console_tail': [x for x in (out + err).splitlines() if x][-5:]}
    (run_dir / ('capture_%s.json' % phase)).write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n')
    if result is None:
        raise RuntimeError('capture_%s_missing_result_json' % phase)
    return result, payload


def build_move_argv(args):
    argv = [sys.executable, str(MOVE)]
    if args.deltas is not None:
        argv += ['--deltas=' + args.deltas]
    if args.servo_id is not None:
        argv += ['--servo-id', str(args.servo_id)]
    if args.delta is not None:
        argv += ['--delta=' + str(args.delta)]
    if args.source is not None:
        argv += ['--source', args.source]
    if args.tolerance is not None:
        argv += ['--tolerance', str(args.tolerance)]
    if args.duration is not None:
        argv += ['--duration', str(args.duration)]
    if args.max_iters is not None:
        argv += ['--max-iters', str(args.max_iters)]
    if args.max_step is not None:
        argv += ['--max-step', str(args.max_step)]
    if args.settle_extra is not None:
        argv += ['--settle-extra', str(args.settle_extra)]
    if args.allow_duplicate:
        argv.append('--allow-duplicate')
    if args.skip_heartbeat:
        argv.append('--skip-heartbeat')
    if args.dry_run:
        argv.append('--dry-run')
    if args.yes:
        argv.append('--yes')
    return argv


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_argument_group('movement (forwarded to servo_delta_move.py)')
    group.add_argument('--deltas', default=None, help='six deltas for ID1..ID6, zeros allowed')
    group.add_argument('--delta', default=None, help='single-axis delta')
    group.add_argument('--servo-id', type=int, default=None, choices=range(1, 7))
    group.add_argument('--source', choices=('cache', 'hw'), default=None)
    group.add_argument('--tolerance', type=int, default=None)
    group.add_argument('--duration', type=float, default=None)
    group.add_argument('--max-iters', type=int, default=None)
    group.add_argument('--max-step', type=int, default=None)
    group.add_argument('--settle-extra', type=float, default=None)
    group.add_argument('--allow-duplicate', action='store_true')
    group.add_argument('--skip-heartbeat', action='store_true')
    group.add_argument('--dry-run', action='store_true')
    group.add_argument('--yes', action='store_true')
    parser.add_argument('--no-move', action='store_true', help='capture before/after only')
    parser.add_argument('--tag', default='', help='suffix for the run directory name')
    parser.add_argument('--output-root', default=str(DEFAULT_DATA))
    parser.add_argument('--post-settle', type=float, default=2.0,
                        help='seconds to wait after the move before the after capture')
    parser.add_argument('--capture-timeout', type=float, default=10.0)
    parser.add_argument('--config', default=str(DEFAULT_CONFIG))
    args = parser.parse_args(argv)

    if not CAPTURE.is_file() or not MOVE.is_file():
        print(json.dumps({'status': 'ERROR', 'reason': 'missing_capture_or_move_script'}))
        return 2
    motion_requested = any(x is not None for x in (args.deltas, args.delta)) and not args.no_move
    if motion_requested and not args.dry_run and not args.yes:
        print(json.dumps({'status': 'REFUSED',
                          'reason': 'real move needs --yes (or --dry-run / --no-move)'}))
        return 2

    stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
    run_id = 'visual_move_%s' % stamp + (('_' + args.tag) if args.tag else '')
    run_dir = Path(args.output_root) / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    target, password = load_target(args.config)
    summary = {'schema': 'visual_move_capture_v1', 'run_id': run_id,
               'run_dir': str(run_dir), 'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
               'movement': 'skipped' if args.no_move else ('dry_run' if args.dry_run else 'commanded'),
               'camera_pixels_are_not_geometry': True,
               'servo_readback_is_not_contact_force': True}

    try:
        upload(target, password, CAPTURE, '/tmp/capture_red_block_rgb.py')
        probe_src = run_dir / 'probe_source.py'
        probe_src.write_text(PROBE)
        upload(target, password, probe_src, '/tmp/servo_arm_probe.py')
        depth_src = run_dir / 'depth_source.py'
        depth_src.write_text(DEPTH_PROBE)
        upload(target, password, depth_src, '/tmp/depth_sample.py')

        before_arm = probe_arm(target, password, run_dir, 'before')
        before_capture, before_meta = capture(target, password, run_id, 'before',
                                              run_dir, args.capture_timeout)
        before_center = (before_capture.get('detection') or {}).get('center_xy_px')
        before_depth = sample_depth(target, password,
                                    *(before_center or [None, None]))

        if args.no_move:
            move = {'status': 'SKIPPED_NO_MOVE', 'rc': 0, 'argv': []}
        else:
            move_argv = build_move_argv(args)
            t0 = time.monotonic()
            proc = subprocess.run(move_argv, text=True, capture_output=True, timeout=240)
            raw = proc.stdout
            tail = raw[raw.find('{'):] if '{' in raw else '{}'
            try:
                parsed = json.loads(tail)
            except ValueError:
                parsed = {'status': 'UNPARSED', 'stdout_tail': raw[-800:]}
            move = {'argv': move_argv[1:], 'rc': proc.returncode,
                    'elapsed_s': round(time.monotonic() - t0, 2),
                    'status': parsed.get('status'), 'result': parsed,
                    'console_tail': proc.stderr.splitlines()[-5:]}
            if proc.returncode != 0:
                move['failed'] = True
        (run_dir / 'move.json').write_text(json.dumps(move, indent=2, ensure_ascii=False) + '\n')

        time.sleep(max(0.0, args.post_settle))
        after_capture, after_meta = capture(target, password, run_id, 'after',
                                            run_dir, args.capture_timeout)
        after_center = (after_capture.get('detection') or {}).get('center_xy_px')
        after_depth = sample_depth(target, password,
                                   *(after_center or [None, None]))
        after_arm = probe_arm(target, password, run_dir, 'after')

        def det(result, key):
            return result.get('detection', {}).get(key) if result else None

        def block_metrics(result):
            det = (result or {}).get('detection') or {}
            tips_m = (result or {}).get('gripper_tip_candidates') or {}
            return {'orientation_deg': det.get('orientation_deg'),
                    'fit_rectangle': det.get('fit_rectangle'),
                    'bounding_box_xyxy_inclusive_px': det.get('bounding_box_xyxy_inclusive_px'),
                    'tip_separation_px': tips_m.get('tip_separation_px'),
                    'tips_status': tips_m.get('status')}

        before_metrics = block_metrics(before_capture)
        after_metrics = block_metrics(after_capture)

        def tips(result):
            block = result.get('gripper_tip_candidates') or {}
            return {'status': block.get('status'),
                    'left': (block.get('left') or {}).get('center_xy_px') if block.get('left') else None,
                    'right': (block.get('right') or {}).get('center_xy_px') if block.get('right') else None}

        center_before = det(before_capture, 'center_xy_px')
        center_after = det(after_capture, 'center_xy_px')
        hw_before = (before_arm.get('result') or {}).get('hardware') or {}
        hw_after = (after_arm.get('result') or {}).get('hardware') or {}
        hw_delta = {}
        for sid in sorted(set(hw_before) | set(hw_after), key=lambda x: int(x)):
            b, a = hw_before.get(sid), hw_after.get(sid)
            hw_delta[str(sid)] = (None if b is None or a is None else int(a) - int(b))
        summary.update({
            'finished_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
            'red_block': {
                'before': {'status': det(before_capture, 'status'),
                           'center_xy_px': center_before,
                           'pixels': det(before_capture, 'pixels')},
                'after': {'status': det(after_capture, 'status'),
                          'center_xy_px': center_after,
                          'pixels': det(after_capture, 'pixels')},
                'center_delta_xy_px': (None if not center_before or not center_after else
                                       [round(center_after[0] - center_before[0], 2),
                                        round(center_after[1] - center_before[1], 2)]),
            },
            'gripper_tips': {'before': tips(before_capture), 'after': tips(after_capture)},
            'arm_hardware_before': hw_before,
            'arm_hardware_after': hw_after,
            'arm_hardware_delta': hw_delta,
            'capture': {'before_rc': before_meta['rc'], 'after_rc': after_meta['rc']},
            'gripper': {
                'before': before_metrics, 'after': after_metrics,
                'orientation_delta_deg': (None if before_metrics['orientation_deg'] is None
                                          or after_metrics['orientation_deg'] is None
                                          else round(after_metrics['orientation_deg']
                                                     - before_metrics['orientation_deg'], 2)),
                'separation_delta_px': (None if before_metrics['tip_separation_px'] is None
                                        or after_metrics['tip_separation_px'] is None
                                        else round(after_metrics['tip_separation_px']
                                                   - before_metrics['tip_separation_px'], 2)),
            },
            'depth': {
                'before': before_depth, 'after': after_depth,
                'delta_mm': (None if not (before_depth or {}).get('median_mm')
                             or not (after_depth or {}).get('median_mm')
                             else after_depth['median_mm'] - before_depth['median_mm']),
            },
            'move': move,
        })
        manifest = {'schema': 'visual_move_manifest_v1', 'run_id': run_id,
                    'argv': [Path(sys.argv[0]).name] + list(argv if argv is not None else sys.argv[1:]),
                    'files': {}, 'probe_source_sha256': sha256(run_dir / 'probe_source.py'),
                    'capture_script_sha256': sha256(CAPTURE),
                    'move_script_sha256': sha256(MOVE),
                    'robot_target': target}
        for path in sorted(run_dir.rglob('*')):
            if path.is_file() and path.name != 'MANIFEST.json':
                manifest['files'][str(path.relative_to(run_dir))] = sha256(path)
        (run_dir / 'MANIFEST.json').write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
        move_ok = args.no_move or args.dry_run or move.get('rc') == 0
        summary['status'] = 'EVIDENCE_SAVED' if move_ok else 'EVIDENCE_SAVED_MOVE_FAILED'
        summary['manifest'] = str(run_dir / 'MANIFEST.json')
        (run_dir / 'summary.json').write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0 if move_ok else 2
    except Exception as exc:
        summary.update({'status': 'ERROR', 'reason': type(exc).__name__,
                        'detail': str(exc)[-800:]})
        (run_dir / 'summary.json').write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
