#!/usr/bin/env python3
"""Visual-servo loop: capture -> plan -> (optional) small move -> capture.

Default is DRY RUN: it captures one frame, prints the provisional step and the
loop budget, and exits without sending anything. Real motion requires
--execute and --yes, plus explicit --max-step/--max-iters/--max-total-step
safety caps. The pixel->pulse mapping is uncalibrated; signs and gains are
arguments, and every iteration records the measured pixel response.

Layout per run (data/visual_servo_<utc>[_tag]/):
  iter_00/capture/{raw,annotated,result}.json
  iter_00/plan.json
  iter_00/move.json              (only when executed)
  iter_01/...                    (next iteration, after a move)
  summary.json MANIFEST.json
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import capture_around_move as cam  # noqa: E402  (upload/capture helpers, no side effects)
import visual_servo_plan as planner  # noqa: E402

DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
MOVE = HERE / 'servo_delta_move.py'


def sha256(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def budget_step(plan, *, max_step, remaining):
    """Pure guard: return {axis: delta} for one iteration or a refusal reason."""
    out = {}
    for suggestion in plan.get('suggestions') or []:
        axis = int(suggestion['servo_id'])
        delta = int(suggestion['delta_pulse'])
        delta = max(-max_step, min(max_step, delta))
        left = int(remaining.get(axis, 0))
        if left <= 0:
            return None, 'axis_%d_budget_exhausted' % axis
        delta = max(-left, min(left, delta))
        if delta == 0:
            continue
        out[axis] = delta
    if not out:
        return None, 'no_step_after_caps'
    return out, None


def run_move(deltas, *, tolerance, duration, settle_extra, move_max_iters=2, timeout=240):
    argv = [sys.executable, str(MOVE), '--source', 'hw',
            '--deltas=' + ','.join(str(deltas.get(i, 0)) for i in range(1, 7)),
            '--tolerance', str(tolerance),
            '--duration', str(duration),
            '--settle-extra', str(settle_extra),
            '--max-iters', str(move_max_iters),
            '--yes']
    proc = subprocess.run(argv, text=True, capture_output=True, timeout=timeout)
    tail = proc.stdout[proc.stdout.find('{'):] if '{' in proc.stdout else '{}'
    try:
        parsed = json.loads(tail)
    except ValueError:
        parsed = {'status': 'UNPARSED', 'stdout_tail': proc.stdout[-600:]}
    return {'argv': argv[3:], 'rc': proc.returncode, 'result': parsed,
            'status': parsed.get('status'),
            'console_tail': proc.stderr.splitlines()[-5:]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--execute', action='store_true',
                    help='actually move; default is dry-run')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--target', choices=('tips_mid', 'image_center', 'point'),
                    default='image_center')
    ap.add_argument('--point', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--tol-px', type=float, default=8.0)
    ap.add_argument('--max-iters', type=int, default=3)
    ap.add_argument('--max-step', type=int, default=10,
                    help='pulses per axis per iteration (default 10; <10 hits deadband)')
    ap.add_argument('--max-total-step', type=int, default=30,
                    help='total pulses per axis across the run (default 30)')
    ap.add_argument('--gain-x', type=float, default=0.7)
    ap.add_argument('--gain-y', type=float, default=0.93)
    ap.add_argument('--deadband', type=float, default=4.0)
    ap.add_argument('--axis-x', type=int, default=6, choices=range(1, 7))
    ap.add_argument('--axis-y', type=int, default=5, choices=range(1, 7))
    ap.add_argument('--sign-x', type=int, default=-1, choices=(-1, 1))
    ap.add_argument('--sign-y', type=int, default=-1, choices=(-1, 1))
    ap.add_argument('--duration', type=float, default=2.0)
    ap.add_argument('--settle-extra', type=float, default=1.0)
    ap.add_argument('--post-move-settle', type=float, default=1.0)
    ap.add_argument('--tolerance', type=int, default=2,
                    help='servo closed-loop tolerance for each move (0 = force a send)')
    ap.add_argument('--move-max-iters', type=int, default=2,
                    help='max internal servo iterations per move')
    ap.add_argument('--diverge-limit', type=float, default=1.2,
                    help='stop if error grows by this factor twice in a row')
    ap.add_argument('--tag', default='')
    ap.add_argument('--output-root', default=str(DEFAULT_DATA))
    ap.add_argument('--capture-timeout', type=float, default=10.0)
    ap.add_argument('--config', default='/ws/docs/真机/tmp/commands/command_config.py')
    args = ap.parse_args(argv)

    if args.execute and not args.yes:
        print(json.dumps({'status': 'REFUSED',
                          'reason': 'execute requires --yes'}))
        return 2
    if args.target == 'point' and not args.point:
        ap.error('--target point requires --point X Y')

    stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
    run_dir = Path(args.output_root) / ('visual_servo_%s' % stamp
                                        + (('_' + args.tag) if args.tag else ''))
    run_dir.mkdir(parents=True, exist_ok=False)
    remaining = {i: args.max_total_step for i in range(1, 7)}
    summary = {'schema': 'visual_servo_loop_v1', 'run_dir': str(run_dir),
               'mode': 'execute' if args.execute else 'dry_run',
               'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
               'motion_sent': False, 'calibration': 'provisional_unverified',
               'limits': {'tol_px': args.tol_px, 'max_iters': args.max_iters,
                          'max_step': args.max_step,
                          'max_total_step': args.max_total_step},
               'iterations': []}

    try:
        target, password = cam.load_target(args.config)
        cam.upload(target, password, cam.CAPTURE, '/tmp/capture_red_block_rgb.py')
        previous_error = None
        diverged = 0
        move_failed = False
        status = 'MAX_ITERS'
        for index in range(args.max_iters + 1):
            iter_dir = run_dir / ('iter_%02d' % index)
            iter_dir.mkdir()
            result, meta = cam.capture(target, password,
                                       '%s_it%02d' % (run_dir.name, index),
                                       'capture', iter_dir, args.capture_timeout)
            plan = planner.plan(result, target=args.target, point=args.point,
                                gain_x=args.gain_x, gain_y=args.gain_y,
                                max_step=args.max_step, deadband=args.deadband,
                                axis_x=args.axis_x, axis_y=args.axis_y,
                                sign_x=args.sign_x, sign_y=args.sign_y)
            (iter_dir / 'plan.json').write_text(json.dumps(plan, indent=2,
                                                           ensure_ascii=False) + '\n')
            row = {'iteration': index, 'capture_rc': meta['rc'],
                   'error_px': plan.get('error_px'),
                   'suggestions': plan.get('suggestions'),
                   'motion_sent': False}
            summary['iterations'].append(row)
            magnitude = (plan.get('error_px') or {}).get('magnitude')

            if magnitude is not None and magnitude <= args.tol_px:
                status = 'CONVERGED'
                break
            if plan.get('reason') == 'red_block_not_detected':
                status = 'RED_NOT_DETECTED'
                break
            if move_failed:
                status = 'MOVE_FAILED'
                break
            if not args.execute:
                deltas, why = budget_step(plan, max_step=args.max_step,
                                          remaining=remaining)
                row['planned_deltas'] = deltas
                row['budget_reason'] = why
                status = 'DRY_RUN_PLAN'
                break
            if index >= args.max_iters:
                status = 'MAX_ITERS'
                break

            deltas, why = budget_step(plan, max_step=args.max_step,
                                      remaining=remaining)
            if not deltas:
                row['budget_reason'] = why
                status = 'BUDGET_STOP'
                break
            for axis, delta in deltas.items():
                remaining[axis] -= abs(delta)
            time.sleep(max(0.0, args.post_move_settle))
            move = run_move(deltas, tolerance=args.tolerance,
                            duration=args.duration,
                            settle_extra=args.settle_extra,
                            move_max_iters=args.move_max_iters)
            (iter_dir / 'move.json').write_text(json.dumps(move, indent=2,
                                                           ensure_ascii=False) + '\n')
            row['move'] = {'deltas': deltas, 'status': move['status'],
                           'rc': move['rc']}
            summary['motion_sent'] = True
            hard_failure = (move.get('status') in ('REFUSED', 'LOOP_ABORT', 'ERROR')
                            or (move['rc'] != 0
                                and move.get('status') not in ('CLOSED_LOOP_UNREACHED',
                                                               'STALLED')))
            if hard_failure:
                # Keep going: the next iteration captures the pixel response,
                # then stops with MOVE_FAILED. UNREACHED/STALLED means the
                # command was sent but the deadband kept it from the tolerance;
                # pixel response decides whether to continue.
                move_failed = True

            if previous_error is not None and magnitude is not None:
                if magnitude > previous_error * args.diverge_limit:
                    diverged += 1
                else:
                    diverged = 0
            previous_error = magnitude
            if diverged >= 2:
                status = 'DIVERGING'
                break
            time.sleep(max(0.0, args.post_move_settle))
        else:
            status = 'MAX_ITERS'

        summary['status'] = status
        summary['remaining_budget'] = remaining
        summary['finished_utc'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        manifest = {'schema': 'visual_servo_manifest_v1', 'run_dir': str(run_dir),
                    'files': {}, 'capture_script_sha256': sha256(cam.CAPTURE),
                    'move_script_sha256': sha256(MOVE),
                    'plan_script_sha256': sha256(Path(planner.__file__))}
        for path in sorted(run_dir.rglob('*')):
            if path.is_file() and path.name != 'MANIFEST.json':
                manifest['files'][str(path.relative_to(run_dir))] = sha256(path)
        (run_dir / 'MANIFEST.json').write_text(json.dumps(manifest, indent=2,
                                                          ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0 if status in ('DRY_RUN_PLAN', 'CONVERGED') else 2
    except Exception as exc:
        summary.update({'status': 'ERROR', 'reason': type(exc).__name__,
                        'detail': str(exc)[-700:]})
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
