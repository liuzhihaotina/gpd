#!/usr/bin/env python3
"""Supervised visual approach: keep the block centered, step closer, never close.

Uses calibrated axes only:
  ID6  horizontal centering (dx)
  ID3  vertical centering (dy)
  ID5  approach (negative pulse = closer)

Each cycle captures RGB+depth, prints the block center error, tip separation and
depth, then (unless --dry-run) sends one small move. It stops on depth target,
max cycles, lost block, depth not improving, or budget exhaustion. The gripper
(ID1) and gripper rotation (ID2) are never commanded. Closing is a separate,
operator-triggered action ("可以抓取").
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import capture_around_move as cam  # noqa: E402
import visual_servo_loop as loopmod  # noqa: E402  (reuses run_move)

DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')


def clamp_step(value, *, max_step, min_step):
    if value == 0:
        return 0
    magnitude = max(min_step, min(max_step, abs(int(value))))
    return magnitude if value > 0 else -magnitude


def plan_cycle(dx, dy, depth_mm, *, tol_px=12.0, max_step6=30, max_step3=30,
               approach_step=20, gain_x=0.64, gain_y=0.51, min_step=10,
               remaining=None, target_depth_mm=None):
    """Pure per-cycle decision; returns action + per-axis deltas."""
    remaining = remaining or {}
    if target_depth_mm is not None and depth_mm is not None and depth_mm <= target_depth_mm:
        return {'action': 'depth_target_reached', 'deltas': {},
                'reason': 'depth %s <= target %s' % (depth_mm, target_depth_mm)}
    if abs(dx) > tol_px or abs(dy) > tol_px:
        deltas = {}
        if abs(dx) > tol_px:
            value = clamp_step(round(-gain_x * dx), max_step=max_step6, min_step=min_step)
            if remaining.get(6, 10 ** 6) <= 0:
                return {'action': 'budget_stop', 'deltas': {}, 'reason': 'id6 budget'}
            deltas[6] = max(-remaining.get(6, 10 ** 6),
                            min(remaining.get(6, 10 ** 6), value))
        if abs(dy) > tol_px:
            value = clamp_step(round(-gain_y * dy), max_step=max_step3, min_step=min_step)
            if remaining.get(3, 10 ** 6) <= 0:
                return {'action': 'budget_stop', 'deltas': {}, 'reason': 'id3 budget'}
            deltas[3] = max(-remaining.get(3, 10 ** 6),
                            min(remaining.get(3, 10 ** 6), value))
        return {'action': 'center', 'deltas': deltas}
    if remaining.get(5, 10 ** 6) <= 0:
        return {'action': 'budget_stop', 'deltas': {}, 'reason': 'id5 budget'}
    step = -abs(int(approach_step))
    step = max(-remaining.get(5, 10 ** 6), step)
    return {'action': 'approach', 'deltas': {5: step}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--execute', action='store_true', help='actually move (default dry-run)')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--target', choices=('image_center', 'point'), default='image_center')
    ap.add_argument('--point', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--tol-px', type=float, default=12.0)
    ap.add_argument('--max-cycles', type=int, default=3)
    ap.add_argument('--approach-step', type=int, default=20,
                    help='ID5 pulses per approach cycle (negative direction applied)')
    ap.add_argument('--max-step6', type=int, default=30)
    ap.add_argument('--max-step3', type=int, default=30)
    ap.add_argument('--min-step', type=int, default=10,
                    help='smallest command per axis (deadband is ~10)')
    ap.add_argument('--max-total-6', type=int, default=90)
    ap.add_argument('--max-total-3', type=int, default=100)
    ap.add_argument('--max-total-5', type=int, default=160)
    ap.add_argument('--target-depth-mm', type=float, default=None,
                    help='stop when block depth reaches this value (optional)')
    ap.add_argument('--min-depth-mm', type=float, default=70.0,
                    help='hard stop if depth drops below this')
    ap.add_argument('--tolerance', type=int, default=2)
    ap.add_argument('--move-max-iters', type=int, default=3)
    ap.add_argument('--duration', type=float, default=2.0)
    ap.add_argument('--settle-extra', type=float, default=1.0)
    ap.add_argument('--post-settle', type=float, default=2.0)
    ap.add_argument('--tag', default='')
    ap.add_argument('--output-root', default=str(DEFAULT_DATA))
    ap.add_argument('--capture-timeout', type=float, default=10.0)
    ap.add_argument('--config', default='/ws/docs/真机/tmp/commands/command_config.py')
    args = ap.parse_args(argv)

    if args.execute and not args.yes:
        print(json.dumps({'status': 'REFUSED', 'reason': 'execute requires --yes'}))
        return 2
    if args.target == 'point' and not args.point:
        ap.error('--target point requires --point X Y')

    stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
    run_dir = Path(args.output_root) / ('visual_approach_%s' % stamp
                                        + (('_' + args.tag) if args.tag else ''))
    run_dir.mkdir(parents=True, exist_ok=False)
    remaining = {3: args.max_total_3, 5: args.max_total_5, 6: args.max_total_6}
    summary = {'schema': 'visual_approach_v1', 'run_dir': str(run_dir),
               'mode': 'execute' if args.execute else 'dry_run',
               'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
               'motion_sent': False, 'gripper_commanded': False,
               'limits': {'tol_px': args.tol_px, 'max_cycles': args.max_cycles,
                          'approach_step': args.approach_step,
                          'min_step': args.min_step,
                          'target_depth_mm': args.target_depth_mm,
                          'min_depth_mm': args.min_depth_mm},
               'cycles': []}

    try:
        target, password = cam.load_target(args.config)
        cam.upload(target, password, cam.CAPTURE, '/tmp/capture_red_block_rgb.py')
        depth_src = run_dir / 'depth_source.py'
        depth_src.write_text(cam.DEPTH_PROBE)
        cam.upload(target, password, depth_src, '/tmp/depth_sample.py')

        previous_depth = None
        no_progress = 0
        status = 'MAX_CYCLES'
        for index in range(args.max_cycles + 1):
            cycle_dir = run_dir / ('cycle_%02d' % index)
            cycle_dir.mkdir()
            result, meta = cam.capture(target, password,
                                       '%s_c%02d' % (run_dir.name, index),
                                       'capture', cycle_dir, args.capture_timeout)
            det = result.get('detection') or {}
            center = det.get('center_xy_px')
            if not center:
                status = 'BLOCK_LOST'
                break
            depth_row = cam.sample_depth(target, password, center[0], center[1])
            depth_mm = depth_row.get('median_mm')
            if depth_mm is None:
                summary['cycles'].append({'cycle': index,
                                          'block_center_xy': [round(center[0], 1),
                                                              round(center[1], 1)],
                                          'depth_error': depth_row})
                status = 'DEPTH_UNAVAILABLE'
                break
            if args.target == 'point':
                tx, ty = args.point
            else:
                tx = (result.get('image_width_px', 640) - 1) / 2.0
                ty = (result.get('image_height_px', 400) - 1) / 2.0
            dx, dy = center[0] - tx, center[1] - ty
            tips = result.get('gripper_tip_candidates') or {}
            plan = plan_cycle(dx, dy, depth_mm, tol_px=args.tol_px,
                              max_step6=args.max_step6, max_step3=args.max_step3,
                              approach_step=args.approach_step, min_step=args.min_step,
                              remaining=remaining,
                              target_depth_mm=args.target_depth_mm)
            row = {'cycle': index, 'block_center_xy': [round(center[0], 1), round(center[1], 1)],
                   'target_xy': [tx, ty], 'error_px': [round(dx, 2), round(dy, 2)],
                   'depth_mm': depth_mm, 'tips_status': tips.get('status'),
                   'tip_separation_px': tips.get('tip_separation_px'),
                   'plan': plan}
            summary['cycles'].append(row)
            (cycle_dir / 'plan.json').write_text(json.dumps(plan, indent=2) + '\n')

            if depth_mm is not None and depth_mm < args.min_depth_mm:
                status = 'MIN_DEPTH_STOP'
                break
            if plan['action'] == 'depth_target_reached':
                status = 'DEPTH_TARGET_REACHED'
                break
            if plan['action'] == 'budget_stop':
                status = 'BUDGET_STOP'
                break
            if not args.execute:
                status = 'DRY_RUN_PLAN'
                break
            if index >= args.max_cycles:
                status = 'MAX_CYCLES'
                break

            deltas = plan.get('deltas') or {}
            if not deltas:
                status = 'NO_STEP'
                break
            if previous_depth is not None and plan['action'] == 'approach':
                if depth_mm is not None and depth_mm >= previous_depth - 1:
                    no_progress += 1
                else:
                    no_progress = 0
                if no_progress >= 2:
                    status = 'DEPTH_NOT_DECREASING'
                    break
            for axis, delta in deltas.items():
                remaining[axis] -= abs(delta)
            move = loopmod.run_move(deltas, tolerance=args.tolerance,
                                    duration=args.duration,
                                    settle_extra=args.settle_extra,
                                    move_max_iters=args.move_max_iters)
            (cycle_dir / 'move.json').write_text(json.dumps(move, indent=2) + '\n')
            row['move'] = {'deltas': deltas, 'status': move['status'], 'rc': move['rc']}
            summary['motion_sent'] = True
            if move.get('status') in ('REFUSED', 'LOOP_ABORT', 'ERROR'):
                status = 'MOVE_FAILED'
                break
            previous_depth = depth_mm
            time.sleep(max(0.0, args.post_settle))
        else:
            status = 'MAX_CYCLES'

        summary['status'] = status
        summary['remaining_budget'] = remaining
        summary['finished_utc'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        summary['next'] = ('operator decides "可以抓取"; then calibrate ID2 rotation and '
                           'close ID1 with tip-separation feedback')
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0 if status in ('DRY_RUN_PLAN', 'DEPTH_TARGET_REACHED') else 2
    except Exception as exc:
        summary.update({'status': 'ERROR', 'reason': type(exc).__name__,
                        'detail': str(exc)[-700:]})
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
