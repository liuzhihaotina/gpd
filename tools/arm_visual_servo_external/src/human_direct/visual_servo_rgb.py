#!/usr/bin/env python3
"""Model-free RGB visual approach: maximize red-block bbox size, keep it centered.

No hand-eye, no IK, no depth. Uses only the RGB frame:
  * center x with ID6, center y with ID3 (calibrated signs)
  * when centered, try a small step on an approach axis (ID4/ID5);
    the next frame decides: bbox width grew -> keep direction,
    shrank -> flip direction, no change -> count a stall.
Never commands ID1 (gripper) or ID2 (rotation). Closing is a separate action.

Default is DRY RUN (one capture + plan, no motion). Execute needs --execute --yes.
"""
import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import capture_around_move as cam  # noqa: E402
import visual_servo_loop as loopmod  # noqa: E402

DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')


def clamp_step(value, *, max_step, min_step):
    if value == 0:
        return 0
    mag = max(min_step, min(max_step, abs(int(value))))
    return mag if value > 0 else -mag


def choose_action(*, dx, dy, width, last_width, last_action,
                  center_tol=35.0, y_tol=30.0, gain_x=0.7, gain_y=0.5,
                  center_step=20, approach_step=10, gain_px=2.0,
                  axis_candidates=(5, 4), stall_limit=2, stalls=0):
    """Pure per-cycle decision. last_action = (axis, sign) or None."""
    if abs(dx) > center_tol:
        return {'action': 'center_x', 'deltas': {6: clamp_step(round(-gain_x * dx),
                                                               max_step=center_step, min_step=10)}}
    if abs(dy) > y_tol:
        return {'action': 'center_y', 'deltas': {3: clamp_step(round(-gain_y * dy),
                                                               max_step=center_step, min_step=10)}}
    if last_action is None:
        axis = axis_candidates[0]
        return {'action': 'approach', 'axis': axis, 'sign': -1,
                'deltas': {axis: -abs(approach_step)}, 'note': 'first_trial'}
    axis, sign = last_action
    if last_width is not None and width is not None:
        delta = width - last_width
        if delta <= -gain_px:
            sign = -sign
            return {'action': 'approach', 'axis': axis, 'sign': sign,
                    'deltas': {axis: sign * abs(approach_step)},
                    'note': 'flip_direction', 'width_delta': delta}
        if delta < gain_px:
            stalls += 1
            if stalls >= stall_limit:
                remaining = [a for a in axis_candidates if a != axis]
                if remaining:
                    return {'action': 'approach', 'axis': remaining[0], 'sign': -1,
                            'deltas': {remaining[0]: -abs(approach_step)},
                            'note': 'switch_axis', 'stalls': stalls}
                return {'action': 'stalled', 'deltas': {},
                        'note': 'no_axis_growth', 'stalls': stalls}
            return {'action': 'approach', 'axis': axis, 'sign': sign,
                    'deltas': {axis: sign * abs(approach_step)},
                    'note': 'no_gain_retry', 'stalls': stalls}
        return {'action': 'approach', 'axis': axis, 'sign': sign,
                'deltas': {axis: sign * abs(approach_step)},
                'note': 'growing', 'width_delta': delta, 'stalls': 0}
    return {'action': 'approach', 'axis': axis, 'sign': sign,
            'deltas': {axis: sign * abs(approach_step)}, 'note': 'no_width_reference'}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--target-width-px', type=float, default=None,
                    help='stop when bbox width reaches this (operator-defined grasp size)')
    ap.add_argument('--center-tol', type=float, default=35.0)
    ap.add_argument('--y-tol', type=float, default=30.0)
    ap.add_argument('--approach-step', type=int, default=10)
    ap.add_argument('--center-step', type=int, default=20)
    ap.add_argument('--max-cycles', type=int, default=4)
    ap.add_argument('--max-total-4', type=int, default=80)
    ap.add_argument('--max-total-5', type=int, default=80)
    ap.add_argument('--max-total-3', type=int, default=80)
    ap.add_argument('--max-total-6', type=int, default=80)
    ap.add_argument('--gain-px', type=float, default=2.0)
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

    stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
    run_dir = Path(args.output_root) / ('visual_rgb_%s' % stamp
                                        + (('_' + args.tag) if args.tag else ''))
    run_dir.mkdir(parents=True, exist_ok=False)
    remaining = {3: args.max_total_3, 4: args.max_total_4,
                 5: args.max_total_5, 6: args.max_total_6}
    summary = {'schema': 'visual_rgb_approach_v1', 'run_dir': str(run_dir),
               'mode': 'execute' if args.execute else 'dry_run',
               'uses': 'rgb_only', 'motion_sent': False, 'gripper_commanded': False,
               'feature': 'red_block_bbox_width_px',
               'limits': {'target_width_px': args.target_width_px,
                          'center_tol': args.center_tol, 'y_tol': args.y_tol,
                          'approach_step': args.approach_step,
                          'max_cycles': args.max_cycles},
               'cycles': []}
    try:
        target, password = cam.load_target(args.config)
        cam.upload(target, password, cam.CAPTURE, '/tmp/capture_red_block_rgb.py')
        last_width = None
        last_action = None
        stalls = 0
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
            bbox = det.get('bounding_box_xyxy_inclusive_px') or [0, 0, 0, 0]
            width = bbox[2] - bbox[0] + 1
            tx = (result.get('image_width_px', 640) - 1) / 2.0
            ty = (result.get('image_height_px', 400) - 1) / 2.0
            dx, dy = center[0] - tx, center[1] - ty
            tips = result.get('gripper_tip_candidates') or {}
            plan = choose_action(dx=dx, dy=dy, width=width, last_width=last_width,
                                 last_action=last_action, center_tol=args.center_tol,
                                 y_tol=args.y_tol, center_step=args.center_step,
                                 approach_step=args.approach_step,
                                 gain_px=args.gain_px, stalls=stalls)
            row = {'cycle': index, 'block_center_xy': [round(center[0], 1), round(center[1], 1)],
                   'error_px': [round(dx, 2), round(dy, 2)], 'bbox_width_px': width,
                   'bbox_height_px': bbox[3] - bbox[1] + 1,
                   'pixels': det.get('pixels'),
                   'tips_status': tips.get('status'),
                   'tip_separation_px': tips.get('tip_separation_px'),
                   'plan': plan}
            summary['cycles'].append(row)
            (cycle_dir / 'plan.json').write_text(json.dumps(plan, indent=2) + '\n')

            if args.target_width_px is not None and width >= args.target_width_px:
                status = 'WIDTH_TARGET_REACHED'
                break
            if plan['action'] == 'stalled':
                status = 'STALLED'
                break
            if not args.execute:
                status = 'DRY_RUN_PLAN'
                break
            if index >= args.max_cycles:
                status = 'MAX_CYCLES'
                break
            deltas = plan.get('deltas') or {}
            for axis, delta in deltas.items():
                if axis in remaining:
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
            if plan.get('action') == 'approach':
                last_action = (plan['axis'], plan['sign'])
                stalls = int(plan.get('stalls', 0)) if 'width_delta' not in plan else 0
            last_width = width
            time.sleep(max(0.0, args.post_settle))
        else:
            status = 'MAX_CYCLES'

        summary.update({'status': status, 'remaining_budget': remaining,
                        'last_width_px': last_width, 'last_action': last_action,
                        'finished_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                        'next': 'operator decides "可以抓取"; then close ID1 with tip-separation feedback'})
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0 if status in ('DRY_RUN_PLAN', 'WIDTH_TARGET_REACHED') else 2
    except Exception as exc:
        summary.update({'status': 'ERROR', 'reason': type(exc).__name__,
                        'detail': str(exc)[-600:]})
        (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2,
                                                         ensure_ascii=False) + '\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
