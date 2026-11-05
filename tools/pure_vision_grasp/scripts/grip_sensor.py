#!/usr/bin/env python3
"""Use the gripper itself as a contact sensor (no force sensor needed).

The servo reports its position again (after the SDK read fix), so the pulse at
which the fingers stop moving is a measurement:

    close on air        -> fingers travel all the way, stall near the closed stop
    close on the block  -> fingers stop early, roughly jaw_width/6 pulses earlier

Protocol, deliberately boring:

* every ID1 command is an ABSOLUTE target inside ``ID1_BOUNDS`` - the previous
  version sent fixed deltas like -420 and drove the jaws past their mechanical
  stop, which shifted the servo zero by ~90 pulses. Never again.
* closing advances in small steps and stops at the first STALLED report, so
  contact is gentle.
* "free close" is re-measured every run instead of being hardcoded, because the
  mechanical zero can drift.

Commands:
    python3 grip_sensor.py free            # measure the free-close value, 2x
    python3 grip_sensor.py probe           # open, close slowly, report stall
    python3 grip_sensor.py search --steps 6 --id5-step -15 --yes
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
HD = REPO / 'tools/arm_visual_servo_external/src/human_direct'
MOVE = HD / 'servo_delta_move.py'
CAPTURE = HD / 'capture_around_move.py'
OUT = REPO / 'tools/pure_vision_grasp/data/grip_sensor_20261028'

ID1_BOUNDS = (175, 660)      # 175 = nearly wide open (physical limit 160), 660 = fully closed      # stay off both mechanical stops (open 129, closed ~590)
ID1_OPEN = 240          # start close from here: 185 wastes 8 moves of free travel
MAX_STEP = 60                # per command
CLOSE_STEP = 50              # gentle contact
GRIP_MARGIN = 100            # stall must beat free-close by this much to count as a grip

sys.path.insert(0, str(HD))


def _run(argv, timeout=180):
    completed = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    index = completed.stdout.find('{')
    if index < 0:
        return {'status': 'NO_JSON', 'tail': (completed.stdout + completed.stderr)[-200:]}
    return json.loads(completed.stdout[index:])


def read_axes():
    payload = _run([sys.executable, str(MOVE), '--deltas=0,0,0,0,0,0',
                    '--source', 'hw', '--tolerance', '2', '--yes'], timeout=90)
    axes = payload.get('axes') or []
    return {item['id']: item['current'] for item in axes}


def move(deltas, tolerance=2):
    text = ','.join(str(int(v)) for v in deltas)
    payload = _run([sys.executable, str(MOVE), f'--deltas={text}', '--source', 'hw',
                    '--tolerance', str(tolerance), '--yes', '--allow-duplicate'])
    hw = payload.get('final_hardware') or {}
    return payload.get('status'), hw.get('1', hw.get(1))


def clampi(value):
    return max(ID1_BOUNDS[0], min(ID1_BOUNDS[1], int(value)))


def goto_id1(target):
    """Absolute ID1 move in bounded steps; refuses to go outside bounds."""
    target = clampi(target)
    for _ in range(6):
        now = read_axes().get(1)
        if now is None:
            return 'READ_FAILED', None
        delta = max(-MAX_STEP, min(MAX_STEP, target - now))
        if delta == 0:
            return 'AT_TARGET', now
        status, seen = move([delta, 0, 0, 0, 0, 0], tolerance=8)
        if status == 'REFUSED':
            return 'REFUSED', seen
    return 'NOT_REACHED', read_axes().get(1)


CONTACT_ADVANCE = 10   # a commanded +step that moves less than this is contact


def close_until_stall(step=CLOSE_STEP):
    """Close in small steps; return (stall_value, status).

    A single STALLED report is NOT contact: with tolerance 2 the servo often
    misses by 3-7 pulses and reports STALLED on a perfectly free jaw (measured
    2026-10-28: free close reported 232 and 311 on two identical runs). Contact
    is decided by *advance*, not by status.
    """
    now = read_axes().get(1)
    if now is None:
        return None, 'READ_FAILED'
    small = 0
    for _ in range(14):
        if now >= ID1_BOUNDS[1] - 5:
            return now, 'REACHED_BOUND'
        want = min(ID1_BOUNDS[1], now + step)
        status, seen = move([want - now, 0, 0, 0, 0, 0], tolerance=8)
        if seen is None:
            return now, 'NO_READBACK_' + str(status)
        advanced = seen - now
        now = seen
        if advanced < CONTACT_ADVANCE:
            small += 1
            if small >= 2:
                return now, 'CONTACT'
        else:
            small = 0
    return now, 'MAX_STEPS'


def grip_probe():
    """Open, then close slowly. Returns the stall value."""
    goto_id1(ID1_OPEN)
    stall, status = close_until_stall()
    return {'stall_id1': stall, 'status': status}


def free_close(repeats=2):
    values = []
    for _ in range(repeats):
        result = grip_probe()
        values.append(result)
        goto_id1(ID1_OPEN)
        time.sleep(0.3)
    return values


def capture_wrist(tag):
    payload = _run([sys.executable, str(CAPTURE), '--no-move', '--tag', tag], timeout=120)
    summary_path = Path(payload.get('manifest', '')).parent / 'summary.json'
    if not summary_path.is_file():
        return {}
    summary = json.loads(summary_path.read_text())
    red = (summary.get('red_block') or {}).get('before') or {}
    tips = (summary.get('gripper_tips') or {}).get('before') or {}
    return {'u': (red.get('center_xy_px') or [None])[0],
            'v': ((red.get('center_xy_px') or [None, None])[1]),
            's': round(red['pixels'] ** 0.5, 2) if red.get('pixels') else None,
            'tips': tips.get('status'),
            'hw': summary.get('arm_hardware_before')}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('free')
    sub.add_parser('probe')
    p_search = sub.add_parser('search')
    p_search.add_argument('--steps', type=int, default=6)
    p_search.add_argument('--id5-step', type=int, default=-15)
    p_search.add_argument('--s-target', type=float, default=115.0)
    p_search.add_argument('--yes', action='store_true')
    args = parser.parse_args(argv)

    OUT.mkdir(parents=True, exist_ok=True)

    if args.command == 'free':
        print(json.dumps({'free_close': free_close(2)}, ensure_ascii=False))
        return 0

    if args.command == 'probe':
        print(json.dumps(grip_probe(), ensure_ascii=False))
        return 0

    if not args.yes:
        parser.error('search needs --yes (physical motion)')

    log_path = OUT / 'search.jsonl'
    baseline = free_close(2)
    free_value = min(v['stall_id1'] for v in baseline if v.get('stall_id1'))
    print(f'free-close baseline: {free_value} ({baseline})', flush=True)
    grip_threshold = free_value - GRIP_MARGIN
    print(f'grip threshold: stall < {grip_threshold}', flush=True)

    for step in range(args.steps):
        state = capture_wrist(f'search_{step}_pre')
        print(f'step {step}: s={state.get("s")} u={state.get("u")} v={state.get("v")}', flush=True)
        result = grip_probe()
        record = {'step': step, 'pre': state, **result, 'free': free_value,
                  'ts': time.strftime('%H:%M:%S')}
        with open(log_path, 'a', encoding='utf-8') as fh:
            fh.write(json.dumps(record, ensure_ascii=False) + '\n')
            fh.flush()
            os.fsync(fh.fileno())
        print('   probe:', json.dumps(result, ensure_ascii=False), flush=True)
        if result.get('stall_id1') is not None and result['stall_id1'] < grip_threshold:
            print('   *** STALL WELL BELOW FREE CLOSE - something is between the jaws ***',
                  flush=True)
            return 0
        # not gripped: reopen, advance, and try again
        goto_id1(ID1_OPEN)
        move([0, 0, 0, 0, args.id5_step, 0])
        if state.get('s') is not None and state['s'] >= args.s_target:
            print(f'   s reached {state["s"]} >= target {args.s_target}', flush=True)
    goto_id1(ID1_OPEN)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
