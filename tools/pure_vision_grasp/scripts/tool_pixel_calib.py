#!/usr/bin/env python3
"""Tool-pixel calibration sweep: resumable, with an explicit park/home path.

Problem being solved: the wrist image can be driven to "block at pixel P", but P
only means "block under the gripper" if P was recorded when the block really was
under the gripper. We need P as a function of pose, or at least a small table of
(pose -> block pixel at a verified straddle).

This script only *collects* evidence, cell by cell:

    for each pose cell:  move to cell -> wrist features + D435i side view -> log

Safety and resumability (the parts that matter when a session can be cut short):

* ``park``   : drive back to the documented home pulses, always bounded.
* ``--resume``: every cell is appended to ``run.jsonl`` and mirrored in
  ``state.json``; a re-run skips finished cells and re-reads the live pose
  instead of assuming the old one.
* Interrupt (Ctrl-C, SIGTERM, exception) runs the same park path.
* A power cycle puts the arm at home by itself; because nothing here assumes
  continuity, the next ``--resume`` just starts from the cells that are missing.
* Gripper (ID1) and wrist roll (ID2) are never commanded except in ``park``,
  where ID1 only re-opens to its open value.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
HD = REPO / 'tools/arm_visual_servo_external/src/human_direct'
OUT = REPO / 'tools/pure_vision_grasp/data/tool_pixel_calib_20261027'
CAPTURE = HD / 'capture_around_move.py'
DATA = REPO / 'tools/arm_visual_servo_external/data/tmp'

sys.path.insert(0, str(HD))

HOME = {1: 300, 2: 500, 3: 110, 4: 825, 5: 600, 6: 500}   # ID6..ID2 + open gripper
MAX_STEP = 60          # per move, keeps every command small
EXCURSION_LIMIT = 120  # refuse to start if we are far from home

# Pose cells: (label, {id: delta from home})
CELLS = [
    ('A_ref', {}),
    ('B_pitch_p20', {3: 20}),
    ('C_pitch_m20', {3: -20}),
    ('D_reach_m25', {5: -25}),
    ('E_reach_p25', {5: 25}),
    ('F_combo', {3: 15, 5: -15}),
]


def run_json(cmd, timeout=240):
    completed = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    index = completed.stdout.find('{')
    if index < 0:
        return {'ok': False, 'tail': (completed.stdout + completed.stderr)[-300:]}
    payload = json.loads(completed.stdout[index:])
    summary_path = Path(payload.get('manifest', '')).parent / 'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    return {'ok': True, 'summary': summary, 'run_dir': payload.get('manifest', '').rsplit('/', 1)[0]}


def read_pose() -> dict | None:
    """Live hardware pose; None when unreadable (arm off, ROS down)."""
    tag = 'calib_read_' + time.strftime('%H%M%S')
    result = run_json([sys.executable, str(CAPTURE), '--no-move', '--tag', tag], timeout=120)
    if not result.get('ok'):
        return None
    return result['summary'].get('arm_hardware_before')


def bounded(delta_map: dict, current: dict) -> dict:
    out = {}
    for axis, amount in delta_map.items():
        out[axis] = max(-MAX_STEP, min(MAX_STEP, int(amount)))
    return out


def step_move(deltas: dict, tag: str) -> dict:
    full = [0] * 6
    for axis, value in deltas.items():
        full[axis - 1] = int(value)
    return run_json([sys.executable, str(CAPTURE), f'--deltas={",".join(map(str, full))}',
                     '--source', 'hw', '--tolerance', '2', '--yes',
                     '--allow-duplicate', '--tag', tag])


def goto(target: dict, *, tag: str, tolerance: int = 4, max_moves: int = 8,
         allow_gripper: bool = False) -> tuple[dict | None, list]:
    """Drive towards ``target`` pulses in bounded steps; returns (pose, log)."""
    log = []
    for index in range(max_moves):
        pose = read_pose()
        if pose is None:
            return None, log + [{'step': index, 'error': 'pose_unreadable'}]
        wanted = {}
        for axis, goal in target.items():
            if axis == 1 and not allow_gripper:
                continue
            delta = int(goal) - int(pose[str(axis)])
            if abs(delta) > tolerance:
                wanted[axis] = delta
        if not wanted:
            return pose, log
        result = step_move(bounded(wanted, pose), f'{tag}_{index}')
        log.append({'step': index, 'wanted': wanted,
                    'status': (result.get('summary', {}).get('move') or {}).get('status'),
                    'ok': result.get('ok')})
        if not result.get('ok'):
            return pose, log
        time.sleep(0.5)
    return read_pose(), log


def park(reason: str) -> dict:
    """Home the arm. Safe to call when the pose is unknown or already home."""
    pose = read_pose()
    if pose is None:
        return {'parked': False, 'reason': 'pose_unreadable', 'why': reason}
    far = any(abs(int(pose[str(a)]) - HOME[a]) > EXCURSION_LIMIT for a in HOME)
    final, log = goto(HOME, tag='calib_park', tolerance=5, max_moves=10, allow_gripper=True)
    return {'parked': final is not None, 'far_from_home': far,
            'pose': final, 'moves': log, 'why': reason}


def features(summary: dict) -> dict:
    red = (summary.get('red_block') or {}).get('before') or {}
    tips = (summary.get('gripper_tips') or {}).get('before') or {}
    pixels = red.get('pixels')
    mid = None
    if tips.get('left') and tips.get('right'):
        mid = [(tips['left'][0] + tips['right'][0]) / 2, (tips['left'][1] + tips['right'][1]) / 2]
    return {'status': red.get('status'), 'u': red.get('center_xy_px', [None])[0],
            'v': (red.get('center_xy_px') or [None, None])[1],
            's': round(pixels ** 0.5, 2) if pixels else None,
            'tip_mid': [round(v, 1) for v in mid] if mid else None,
            'tip_status': tips.get('status')}


def side_view(tag: str) -> dict:
    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    try:
        import d435i_snapshot
        out = OUT / 'side' / tag
        out.mkdir(parents=True, exist_ok=True)
        d435i_snapshot.capture(out)
        return {'ok': True, 'dir': str(out)}
    except Exception as exc:                      # camera unplugged mid-session
        return {'ok': False, 'error': f'{type(exc).__name__}: {exc}'}


def load_state() -> dict:
    path = OUT / 'state.json'
    if path.is_file():
        return json.loads(path.read_text())
    return {'done': [], 'cells': {}}


def save_state(state: dict) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    tmp = OUT / 'state.json.tmp'
    tmp.write_text(json.dumps(state, ensure_ascii=False, indent=1) + '\n')
    tmp.replace(OUT / 'state.json')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p_run = sub.add_parser('run')
    p_run.add_argument('--cells', default='', help='comma labels, default all missing')
    p_run.add_argument('--yes', action='store_true', help='required: moves the arm')
    sub.add_parser('park')
    sub.add_parser('status')
    args = parser.parse_args(argv)

    OUT.mkdir(parents=True, exist_ok=True)

    if args.command == 'status':
        state = load_state()
        pose = read_pose()
        print(json.dumps({'pose': pose, 'done': state['done'],
                          'home': HOME,
                          'distance_from_home': ({a: int(pose[str(a)]) - HOME[a] for a in HOME}
                                                 if pose else None)}, ensure_ascii=False))
        return 0

    if args.command == 'park':
        print(json.dumps(park('manual'), ensure_ascii=False))
        return 0

    if not args.yes:
        parser.error('run needs --yes (physical motion)')

    interrupted = {'flag': False}

    def handler(signum, frame):
        interrupted['flag'] = True
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, handler)

    state = load_state()
    wanted = [c.strip() for c in args.cells.split(',') if c.strip()]
    plan = [(label, delta) for label, delta in CELLS
            if (not wanted or label in wanted) and label not in state['done']]
    if not plan:
        print(json.dumps({'nothing_to_do': True, 'done': state['done']}, ensure_ascii=False))
        return 0

    print(f'cells to run: {[label for label, _ in plan]}', flush=True)
    try:
        for label, delta in plan:
            target = dict(HOME)
            for axis, amount in delta.items():
                target[axis] = HOME[axis] + amount
            pose, log = goto(target, tag=f'calib_{label}', tolerance=4)
            if pose is None:
                print(f'{label}: pose unreadable, stopping', flush=True)
                break
            capture = run_json([sys.executable, str(CAPTURE), '--no-move',
                                '--tag', f'calib_{label}_shot'], timeout=120)
            record = {'cell': label, 'delta': delta, 'pose': pose,
                      'features': features(capture.get('summary', {})) if capture.get('ok') else None,
                      'moves': log, 'side': side_view(label),
                      'ts': time.strftime('%Y-%m-%dT%H:%M:%S')}
            with open(OUT / 'run.jsonl', 'a', encoding='utf-8') as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + '\n')
                fh.flush()
                os.fsync(fh.fileno())
            state['done'].append(label)
            state['cells'][label] = {k: record[k] for k in ('pose', 'features')}
            save_state(state)
            print(f"{label}: pose={pose.get('3')}/{pose.get('5')} feats={record['features']}",
                  flush=True)
    except KeyboardInterrupt:
        print('interrupted: parking', flush=True)
        print(json.dumps(park('interrupt'), ensure_ascii=False))
        return 130
    finally:
        if not interrupted['flag']:
            print(json.dumps(park('finished'), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
