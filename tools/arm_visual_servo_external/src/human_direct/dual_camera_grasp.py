#!/usr/bin/env python3
"""Autonomous dual-camera grasp: wrist RGB approach + D435i external check.

Step sizes come from the measured image Jacobian (A4), not magic numbers:

    dq6 = -dx / J[u,6]        (horizontal centring)
    dq3 = -dy / J[v,3]        (vertical centring)
    dq5 = (s* - s) / J[s,5]   (depth, from the width target; s = sqrt(pixels))

Sequence (no extrinsics required):
  1. wrist RGB: center block, approach until fitted width reaches target;
  2. D435i: measure jaw faces / block edges, correct ID2 in small steps;
  3. close ID1 stepwise until target or blocked;
  4. small lift and D435i before/after comparison for held vs slip.
Requires --execute --yes. Leaves gripper closed; never releases.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import external_grasp_check as ext  # noqa: E402
import d435i_snapshot  # noqa: E402
import resident_servo_core as core  # noqa: E402
import episode_log  # noqa: E402

ROOT = Path('/ws/tools/arm_visual_servo_external')
DATA = ROOT / 'data/tmp'
CAPTURE = HERE / 'capture_around_move.py'
MOVE = HERE / 'servo_delta_move.py'


def run_json(command, timeout=180):
    completed = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    index = completed.stdout.find('{')
    if index < 0:
        raise RuntimeError(f'no_json rc={completed.returncode} tail={completed.stdout[-300:]}')
    return json.loads(completed.stdout[index:]), completed.returncode


def clamp(value, low, high):
    return max(low, min(high, value))


def wrist_capture(tag):
    payload, _ = run_json([sys.executable, str(CAPTURE), '--no-move', '--tag', tag])
    red = (payload.get('red_block') or {}).get('before') or {}
    grip = (payload.get('gripper') or {}).get('before') or {}
    fit = grip.get('fit_rectangle') or {}
    width = max(fit.get('size_wh_px') or [0, 0])
    return {'payload': payload, 'run_dir': payload.get('run_dir'), 'center': red.get('center_xy_px'),
            'pixels': red.get('pixels'), 'status': red.get('status'), 'width': width,
            'fit': fit, 'hw': payload.get('arm_hardware_before')}


def move(deltas, tag, tolerance=3):
    text = ','.join(str(int(value)) for value in deltas)
    payload, code = run_json([sys.executable, str(MOVE), '--source', 'hw',
                              f'--deltas={text}', '--tolerance', str(tolerance), '--yes'])
    result = payload.get('result', payload)
    return payload, result, code


def external_capture(path):
    meta = d435i_snapshot.capture(path)
    rgb = ext._load_rgb(path / 'rgb.png')
    analysis = ext.analyze_frame(rgb)
    ext.annotate(rgb, analysis).save(path / 'annotated.png')
    (path / 'result.json').write_text(json.dumps(
        {'schema': 'external_grasp_check_v1', 'analysis': analysis}, indent=2,
        ensure_ascii=False) + '\n')
    return {'meta': meta, 'analysis': analysis, 'rgb_path': path / 'rgb.png'}


def _jacobian_rows():
    j = core.jacobian_matrix((6, 5, 3))     # rows u, v, s
    return {'du6': float(j[0, 0]), 'dv3': float(j[1, 2]), 'ds5': float(j[2, 1])}


def _pulse_from(error, gain_per_pulse, limit, minimum=1):
    """Pulse step that cancels ``error`` for a column of the measured Jacobian.

    Sign comes from the raw solution, not from the rounded one: rounding a
    small negative step to 0 must still command -minimum, never +minimum.
    """
    if gain_per_pulse == 0.0:
        raise ValueError('zero_jacobian_column')
    raw = -error / gain_per_pulse
    step = clamp(round(raw), -limit, limit)
    if step == 0 and abs(error) > 0:
        step = minimum if raw > 0 else -minimum
    return int(step)


def _log_step(writer, capture, deltas, result):
    if writer is None:
        return
    hw = capture.get('hw') or {}
    hw = {str(i): int(hw.get(str(i))) for i in range(1, 7)}
    final = result.get('final_hardware') or {}
    readback = {str(i): int(final.get(str(i), hw[str(i)])) - hw[str(i)] for i in range(1, 7)}
    pixels = capture.get('pixels')
    writer.add_step(
        time.monotonic(),
        {'hw': hw,
         'features': {'u': (capture.get('center') or [None, None])[0],
                      'v': (capture.get('center') or [None, None])[1],
                      's': math.sqrt(pixels) if pixels else None,
                      'pixels': pixels, 'width': capture.get('width'),
                      'status': capture.get('status')}},
        {'dq': {str(i): int(deltas[i - 1]) for i in range(1, 7)},
         'source': 'servo', 'readback_delta': readback,
         'move_status': result.get('status')})


def approach_wrist(target_width, max_steps, run_dir, step5=20, step4=20, writer=None):
    history = []
    stall = 0
    last_width = None
    use_axis4 = False
    jacobian = _jacobian_rows()
    for index in range(max_steps):
        capture = wrist_capture(f'dual_wrist_{index:02d}')
        history.append({'step': index, 'run_dir': capture['run_dir'], 'center': capture['center'],
                        'width': capture['width'], 'pixels': capture['pixels'], 'hw': capture['hw']})
        if not capture['center']:
            return 'NO_BLOCK', history
        if capture['width'] >= target_width:
            return 'TARGET_WIDTH', history
        dx = capture['center'][0] - 320.0
        dy = capture['center'][1] - 200.0
        if abs(dx) > 25:
            delta6 = _pulse_from(dx, jacobian['du6'], 15)
            payload, result, code = move([0, 0, 0, 0, 0, delta6], f'dual_x_{index:02d}')
        elif abs(dy) > 45:
            delta3 = _pulse_from(dy, jacobian['dv3'], 15)
            payload, result, code = move([0, 0, delta3, 0, 0, 0], f'dual_y_{index:02d}')
        else:
            if last_width is not None and capture['width'] - last_width < 2:
                stall += 1
            else:
                stall = 0
            if stall >= 2:
                use_axis4 = not use_axis4
                stall = 0
            s_now = math.sqrt(capture['pixels']) if capture.get('pixels') else None
            s_target = (s_now * target_width / capture['width']
                        if s_now and capture.get('width') else None)
            if use_axis4:
                delta4 = int(clamp(step4, 1, 30))
                payload, result, code = move([0, 0, 0, delta4, 0, 0], f'dual_a4_{index:02d}')
                deltas = [0, 0, 0, delta4, 0, 0]
            else:
                delta5 = (_pulse_from(s_target - s_now, jacobian['ds5'], 30)
                          if s_now is not None and s_target is not None else -step5)
                payload, result, code = move([0, 0, 0, 0, delta5, 0], f'dual_a5_{index:02d}')
                deltas = [0, 0, 0, 0, delta5, 0]
        history[-1]['move'] = {'status': result.get('status'), 'hw': result.get('final_hardware')}
        history[-1]['width_before_move'] = capture['width']
        _log_step(writer, capture, deltas, result)
        if result.get('status') in ('REFUSED', 'FAILED'):
            return 'MOVE_' + str(result.get('status')), history
        last_width = capture['width']
    return 'MAX_STEPS', history


def align_rotation(run_dir, max_steps=4):
    history = []
    previous_error = None
    flip = False
    for index in range(max_steps):
        snapshot = external_capture(run_dir / f'external_align_{index:02d}')
        analysis = snapshot['analysis']
        history.append({'step': index, 'status': analysis['status'],
                        'parallel_error_deg': analysis.get('parallel_error_deg'),
                        'gaps_px': analysis.get('gaps_px'),
                        'inside': analysis.get('block_inside_opening')})
        error = analysis.get('parallel_error_deg')
        if error is None:
            return 'NO_JAW_ANGLE', history
        if abs(error) <= 3.0:
            return 'ALIGNED', history
        if previous_error is not None and abs(error) > abs(previous_error) + 1.0:
            flip = not flip
        direction = 1 if error > 0 else -1
        if flip:
            direction = -direction
        delta2 = -direction * 5
        payload, result, code = move([0, delta2, 0, 0, 0, 0], f'dual_rot_{index:02d}')
        history[-1]['delta2'] = delta2
        history[-1]['move_status'] = result.get('status')
        if result.get('status') in ('REFUSED', 'FAILED'):
            return 'MOVE_' + str(result.get('status')), history
        previous_error = error
    return 'ROTATION_MAX_STEPS', history


def close_gripper(run_dir, target=550, step=30, max_steps=12):
    history = []
    last_id1 = None
    for index in range(max_steps):
        payload, result, code = move([step, 0, 0, 0, 0, 0], f'dual_close_{index:02d}')
        id1 = (result.get('final_hardware') or {}).get('1')
        history.append({'step': index, 'status': result.get('status'), 'id1': id1,
                        'goal': (result.get('goals') or {}).get('1'),
                        'errors': result.get('final_errors')})
        if result.get('status') in ('REFUSED', 'FAILED'):
            return 'MOVE_' + str(result.get('status')), history
        if id1 is None:
            return 'NO_ID1_READBACK', history
        if last_id1 is not None and id1 < last_id1 + 3:
            return 'BLOCKED_OR_CONTACT', history
        if id1 >= target:
            return 'REACHED_TARGET', history
        last_id1 = id1
    return 'MAX_STEPS', history


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--target-width-px', type=float, default=155.0)
    parser.add_argument('--max-approach-steps', type=int, default=12)
    parser.add_argument('--close-target', type=int, default=550)
    parser.add_argument('--tag', default='dual_grasp')
    parser.add_argument('--episode-dir', default='',
                        help='write an episode log (pvg_episode_v1) under this directory')
    args = parser.parse_args()
    if not (args.execute and args.yes):
        parser.error('--execute --yes required for motion')
    run_dir = DATA / f'dual_grasp_{time.strftime("%Y%m%d_%H%M%S")}_{args.tag}'
    run_dir.mkdir(parents=True, exist_ok=True)
    summary = {'schema': 'dual_camera_grasp_v1', 'run_dir': str(run_dir),
               'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
               'target_width_px': args.target_width_px, 'close_target': args.close_target,
               'phases': {}}
    try:
        initial = wrist_capture('dual_initial')
        summary['initial'] = {k: initial[k] for k in ('center', 'width', 'pixels', 'hw')}
        if not initial['center']:
            summary['status'] = 'ABORT_NO_BLOCK'
            return 1

        status, history = approach_wrist(args.target_width_px, args.max_approach_steps,
                                         run_dir, writer=writer)
        summary['phases']['approach'] = {'status': status, 'history': history}
        if status in ('NO_BLOCK',) or status.startswith('MOVE_'):
            summary['status'] = 'ABORT_' + status
            return 2

        status, history = align_rotation(run_dir)
        summary['phases']['rotation'] = {'status': status, 'history': history}
        if status.startswith('MOVE_'):
            summary['status'] = 'ABORT_' + status
            return 3

        pre_close = external_capture(run_dir / 'external_pre_close')
        summary['phases']['pre_close'] = {
            'status': pre_close['analysis']['status'],
            'parallel_error_deg': pre_close['analysis'].get('parallel_error_deg'),
            'inside': pre_close['analysis'].get('block_inside_opening'),
            'gaps_px': pre_close['analysis'].get('gaps_px')}
        if pre_close['analysis'].get('block_inside_opening') is False:
            summary['status'] = 'ABORT_BLOCK_OUTSIDE_JAWS'
            return 4

        status, history = close_gripper(run_dir, target=args.close_target)
        summary['phases']['close'] = {'status': status, 'history': history}
        if status in ('MOVE_REFUSED', 'MOVE_FAILED', 'NO_ID1_READBACK'):
            summary['status'] = 'ABORT_' + status
            return 5

        before = external_capture(run_dir / 'external_hold_before')
        payload, result, code = move([0, 0, 10, 0, 0, 0], 'dual_lift')
        summary['phases']['lift'] = {'status': result.get('status'),
                                     'hw': result.get('final_hardware')}
        after = external_capture(run_dir / 'external_hold_after')
        comparison = ext.compare_frames(before['analysis'], after['analysis'])
        summary['phases']['verify'] = comparison
        summary['status'] = comparison['status']
        summary['final_hardware'] = result.get('final_hardware')
        return 0 if comparison.get('grasp_confirmed') else 6
    finally:
        summary['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        (run_dir / 'result.json').write_text(json.dumps(summary, indent=2,
                                                        ensure_ascii=False) + '\n')
        print(json.dumps({'run_dir': str(run_dir), 'status': summary.get('status'),
                          'phases': {name: value.get('status')
                                     for name, value in summary.get('phases', {}).items()}},
                         ensure_ascii=False))


if __name__ == '__main__':
    raise SystemExit(main())
