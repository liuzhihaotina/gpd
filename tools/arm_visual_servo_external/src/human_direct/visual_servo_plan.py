#!/usr/bin/env python3
"""Read one RGB frame, print a PROVISIONAL step suggestion; never moves.

Sources:
  --live                 capture a fresh frame inside the robot container
  --result PATH          reuse an existing result.json (offline)
  --image PATH           analyze a local image via capture_red_block_rgb.py

The mapping pixel-error -> servo pulses is NOT calibrated. Output is explicit
about that: `calibration=provisional_unverified`, `executable=false`, and no
ROS publish / servo command of any kind. It only prints numbers.

Error convention: dx,dy = red-block center minus reference point, in pixels
(x right, y down). Suggestion = sign * round(error * gain), capped by
--max-step and suppressed inside --deadband.
"""
import argparse
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAPTURE = HERE / 'capture_red_block_rgb.py'
DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')

PIXEL_AXIS_HELP = ('provisional: x error -> --axis-x (default ID6 base), '
                   'y error -> --axis-y (default ID5); signs unverified')


def tips_midpoint(result):
    tips = (result or {}).get('gripper_tip_candidates') or {}
    left, right = tips.get('left'), tips.get('right')
    if left and right and left.get('center_xy_px') and right.get('center_xy_px'):
        lx, ly = left['center_xy_px']
        rx, ry = right['center_xy_px']
        return ((lx + rx) / 2.0, (ly + ry) / 2.0), 'tips_mid', tips
    return None, None, tips


def plan(result, *, target='image_center', point=None, gain_x=0.2, gain_y=0.2,
         max_step=10, deadband=4, axis_x=6, axis_y=5, sign_x=1, sign_y=1):
    """Pure planning function; returns a dict, never sends anything."""
    result = result or {}
    width = result.get('image_width_px')
    height = result.get('image_height_px')
    detection = result.get('detection') or {}
    status = detection.get('status')
    center = detection.get('center_xy_px')
    caveats = ['pixel coordinates are image coordinates, not world/grasp geometry',
               'tips are dark-blob candidates, not verified contact points']
    tips_status = (result.get('gripper_tip_candidates') or {}).get('status')

    plan_row = {
        'schema': 'visual_servo_plan_v1',
        'dry_run': True,
        'motion_sent': False,
        'executable': False,
        'calibration': 'provisional_unverified',
        'image': {'width': width, 'height': height},
        'detection': {'status': status, 'pixels': detection.get('pixels'),
                      'center_xy_px': center},
        'tips_status': tips_status,
    }
    if status != 'DETECTED_PROXY_ONLY' or not center:
        plan_row.update({'suggestions': [], 'reason': 'red_block_not_detected',
                         'caveats': caveats})
        return plan_row
    if not width or not height:
        plan_row.update({'suggestions': [], 'reason': 'image_size_missing',
                         'caveats': caveats})
        return plan_row

    mid, mid_kind, tips = tips_midpoint(result)
    if target == 'tips_mid' and mid:
        ref, ref_kind = mid, 'tips_mid'
    elif target == 'point' and point:
        ref, ref_kind = (float(point[0]), float(point[1])), 'explicit_point'
    else:
        ref, ref_kind = ((width - 1) / 2.0, (height - 1) / 2.0), 'image_center'
        if target == 'tips_mid':
            caveats.append('tips unavailable (status=%s); fell back to image center'
                           % (tips_status,))

    dx = center[0] - ref[0]
    dy = center[1] - ref[1]
    suggestions = []

    def axis_step(error_px, gain, axis, sign):
        if abs(error_px) <= deadband:
            return None
        pulses = int(round(sign * error_px * gain))
        if pulses == 0:
            pulses = 1 if sign * error_px > 0 else -1
        pulses = max(-max_step, min(max_step, pulses))
        return {'servo_id': axis, 'delta_pulse': pulses,
                'error_px': round(error_px, 2),
                'pulses_per_pixel': gain}

    step_x = axis_step(dx, gain_x, axis_x, sign_x)
    step_y = axis_step(dy, gain_y, axis_y, sign_y)
    if step_x:
        suggestions.append(dict(step_x, based_on='x_error'))
    if step_y:
        suggestions.append(dict(step_y, based_on='y_error'))

    plan_row.update({
        'reference': {'kind': ref_kind, 'xy_px': [round(ref[0], 2), round(ref[1], 2)]},
        'tips': {'status': tips_status,
                 'left': (tips.get('left') or {}).get('center_xy_px'),
                 'right': (tips.get('right') or {}).get('center_xy_px'),
                 'midpoint': None if not mid else [round(mid[0], 2), round(mid[1], 2)]},
        'error_px': {'dx': round(dx, 2), 'dy': round(dy, 2),
                     'magnitude': round((dx * dx + dy * dy) ** 0.5, 2)},
        'mapping': {'axis_x': axis_x, 'axis_y': axis_y,
                    'sign_x': sign_x, 'sign_y': sign_y,
                    'pulses_per_pixel_x': gain_x, 'pulses_per_pixel_y': gain_y,
                    'calibration': 'provisional_unverified',
                    'note': PIXEL_AXIS_HELP},
        'deadband_px': deadband,
        'max_step': max_step,
        'suggestions': suggestions,
        'caveats': caveats,
    })
    if not suggestions:
        plan_row['reason'] = 'within_deadband_or_zero_step'
    return plan_row


def load_target(config_path):
    import importlib.util
    host, user, password = '192.168.43.185', 'pi', 'raspberrypi'
    path = Path(config_path)
    if path.is_file():
        spec = importlib.util.spec_from_file_location('visual_plan_cfg', path)
        if spec and spec.loader:
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            target = getattr(module, 'ROBOT_SSH_TARGET', None)
            if isinstance(target, str) and '@' in target:
                user, host = target.split('@', 1)
            password = getattr(module, 'ARM_SSH_PASSWORD', password) or password
    return f'{user}@{host}', password


def capture_live(args, run_dir):
    sys.path.insert(0, str(HERE))
    import capture_around_move as cam
    target, password = cam.load_target(args.config)
    cam.upload(target, password, CAPTURE, '/tmp/capture_red_block_rgb.py')
    result, meta = cam.capture(target, password, run_dir.name, 'capture',
                               run_dir, args.capture_timeout)
    return result, meta


def capture_offline_image(image, run_dir, timeout_s):
    out = run_dir / 'capture'
    proc = subprocess.run([sys.executable, str(CAPTURE),
                           '--input-image', str(image), '--output-dir', str(out)],
                          text=True, capture_output=True, timeout=timeout_s + 30)
    result_path = out / 'result.json'
    if not result_path.is_file():
        raise RuntimeError('offline_capture_failed:' + (proc.stderr or proc.stdout)[-400:])
    return json.loads(result_path.read_text()), {'rc': proc.returncode,
                                                 'files': sorted(p.name for p in out.iterdir())}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument('--live', action='store_true', help='capture a fresh frame in the container')
    src.add_argument('--result', type=Path, help='existing result.json (offline)')
    src.add_argument('--image', type=Path, help='local image via capture_red_block_rgb.py')
    ap.add_argument('--target', choices=('tips_mid', 'image_center', 'point'),
                    default='image_center')
    ap.add_argument('--point', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--gain-x', type=float, default=0.7, help='command pulses per pixel x (calibrated ~0.70)')
    ap.add_argument('--gain-y', type=float, default=0.93)
    ap.add_argument('--max-step', type=int, default=10)
    ap.add_argument('--deadband', type=float, default=4.0, help='pixels')
    ap.add_argument('--axis-x', type=int, default=6, choices=range(1, 7))
    ap.add_argument('--axis-y', type=int, default=5, choices=range(1, 7))
    ap.add_argument('--sign-x', type=int, default=-1, choices=(-1, 1))
    ap.add_argument('--sign-y', type=int, default=-1, choices=(-1, 1))
    ap.add_argument('--tag', default='')
    ap.add_argument('--output-root', default=str(DEFAULT_DATA))
    ap.add_argument('--capture-timeout', type=float, default=10.0)
    ap.add_argument('--config', default='/ws/docs/真机/tmp/commands/command_config.py')
    args = ap.parse_args(argv)

    if not (args.live or args.result or args.image):
        args.live = True
    if args.target == 'point' and not args.point:
        ap.error('--target point requires --point X Y')

    need_dir = args.live or args.image
    run_dir = None
    result = None
    meta = None
    try:
        if need_dir:
            stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
            name = 'visual_plan_%s' % stamp + (('_' + args.tag) if args.tag else '')
            run_dir = Path(args.output_root) / name
            run_dir.mkdir(parents=True, exist_ok=False)
        if args.result:
            result = json.loads(Path(args.result).read_text())
            meta = {'source': str(args.result)}
            run_dir = Path(args.result).resolve().parent
        elif args.image:
            result, meta = capture_offline_image(args.image, run_dir, args.capture_timeout)
        else:
            result, meta = capture_live(args, run_dir)

        row = plan(result, target=args.target, point=args.point,
                   gain_x=args.gain_x, gain_y=args.gain_y,
                   max_step=args.max_step, deadband=args.deadband,
                   axis_x=args.axis_x, axis_y=args.axis_y,
                   sign_x=args.sign_x, sign_y=args.sign_y)
        row['capture'] = meta
        row['run_dir'] = str(run_dir)
        if run_dir:
            (run_dir / 'plan.json').write_text(json.dumps(row, indent=2, ensure_ascii=False) + '\n')
        print(json.dumps(row, indent=2, ensure_ascii=False))
        return 0 if row.get('suggestions') or row.get('reason') in (
            'within_deadband_or_zero_step',) else 2
    except Exception as exc:
        print(json.dumps({'schema': 'visual_servo_plan_v1', 'dry_run': True,
                          'motion_sent': False, 'executable': False,
                          'status': 'ERROR', 'reason': type(exc).__name__,
                          'detail': str(exc)[-600:]}, indent=2, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
