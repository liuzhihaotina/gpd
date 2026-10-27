#!/usr/bin/env python3
"""A1: single-axis probe sweep for the image Jacobian.

Runs ``capture_around_move.py`` once per probe (before frame + move + after
frame), so every move lands in the archive in the same format the offline fit
already reads. Returns are recorded too: a return move is just another sample.

Design constraints, all deliberate:

* only ID3..ID6, |delta| <= 30, never ID1 (gripper stays open) or ID2;
* probes run as +/- pairs so the pose comes back on its own;
* every probe checks the red block is detected first and aborts the branch if
  it is lost, instead of spending minutes moving a block nobody can see;
* a periodic absolute return pulls any accumulated readback drift back to the
  start pose, with the same closed-loop tolerance the robot already uses;
* stop file: create ``/tmp/a1_stop`` (or Ctrl-C) and the run ends after the
  current probe, never mid-move.

Usage:
    python3 a1_probe.py --plan            # print the sweep, touch nothing
    python3 a1_probe.py --execute --yes   # run it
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
CAPTURE = REPO / 'tools/arm_visual_servo_external/src/human_direct/capture_around_move.py'
CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')
DATA = REPO / 'tools/arm_visual_servo_external/data/tmp'
OUT = REPO / 'tools/pure_vision_grasp/data/a1_probe_20261027'
STOP_FILE = Path('/tmp/a1_stop')

AXES = (3, 4, 5, 6)
MAGNITUDES = (10, 30)
# Two distance cells: the nominal pose, and 20 pulses closer on ID5 (the axis
# the archive uses for approach). Kept small so the block stays in frame and
# inside the workspace.
DISTANCE_CELLS = (('D0', 0), ('D1', -20))


def deltas_for(axis: int, pulse: int) -> list[int]:
    out = [0] * 6
    out[axis - 1] = pulse
    return out


def build_plan() -> list[dict]:
    steps: list[dict] = []
    for cell, approach in DISTANCE_CELLS:
        if approach:
            steps.append({'kind': 'cell', 'cell': cell,
                          'deltas': deltas_for(5, approach),
                          'note': f'enter distance cell {cell} (ID5 {approach:+d})'})
        for axis in AXES:
            for magnitude in MAGNITUDES:
                for sign in (+1, -1):
                    pulse = sign * magnitude
                    steps.append({'kind': 'probe', 'cell': cell, 'axis': axis,
                                  'pulse': pulse, 'deltas': deltas_for(axis, pulse),
                                  'tag': f'a1_{cell}_id{axis}_p{pulse:+d}'})
        if approach:
            steps.append({'kind': 'cell', 'cell': cell + '_exit',
                          'deltas': deltas_for(5, -approach),
                          'note': f'leave distance cell {cell}'})
    return steps


def load_target():
    sys.path.insert(0, str(CONFIG.parent))
    import command_config as cfg
    return {'host': cfg.ROBOT_HOST, 'user': cfg.ROBOT_USER,
            'password': cfg.ARM_SSH_PASSWORD}


def run_capture(deltas: list[int], tag: str, *, timeout: int = 180) -> dict:
    text = ','.join(str(int(v)) for v in deltas)
    command = [sys.executable, str(CAPTURE), f'--deltas={text}', '--source', 'hw',
               '--tolerance', '2', '--yes', '--allow-duplicate', '--tag', tag]
    started = time.monotonic()
    completed = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    elapsed = time.monotonic() - started
    index = completed.stdout.find('{')
    if index < 0:
        return {'ok': False, 'error': 'no_json', 'rc': completed.returncode,
                'tail': (completed.stdout + completed.stderr)[-400:], 'elapsed_s': elapsed}
    payload = json.loads(completed.stdout[index:])
    summary_path = Path(payload.get('manifest', '')).parent / 'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    return {'ok': True, 'payload': payload, 'summary': summary, 'elapsed_s': elapsed,
            'run_dir': payload.get('manifest', '').rsplit('/', 1)[0]}


def block_state(summary: dict, phase: str = 'before') -> dict:
    block = ((summary.get('red_block') or {}).get(phase) or {})
    hw = summary.get(f'arm_hardware_{phase}') or {}
    return {'status': block.get('status'), 'center': block.get('center_xy_px'),
            'pixels': block.get('pixels'), 'hw': hw, 'visible': bool(block.get('center_xy_px'))}


def absolute_return(start_hw: dict, current_hw: dict, limit: int = 40) -> list[int]:
    out = []
    for i in range(1, 7):
        if i == 1:                    # never move the gripper here
            out.append(0)
            continue
        target = int(start_hw.get(str(i), current_hw.get(str(i), 0)))
        now = int(current_hw.get(str(i), target))
        delta = max(-limit, min(limit, target - now))
        out.append(delta)
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--plan', action='store_true')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--max-probes', type=int, default=0)
    parser.add_argument('--out', default=str(OUT))
    args = parser.parse_args(argv)

    plan = build_plan()
    probes = [s for s in plan if s['kind'] == 'probe']
    if args.max_probes:
        plan = [s for s in plan][: max(0, args.max_probes)]
        tag = f'{len([s for s in plan if s["kind"] == "probe"])} 条探针'
    else:
        tag = f'{len(probes)} 条探针'
    if args.plan or not args.execute:
        print(f'计划: {tag}，{len(plan)} 次动作（含进入/退出距离格）')
        for index, step in enumerate(plan):
            print(f"  {index:3d} {step['kind']:5s} {step.get('cell',''):6s} "
                  f"{step.get('tag') or step.get('note','')} deltas={step['deltas']}")
        est = len(plan) * 28 / 60
        print(f'预计 ≈ {est:.0f} min（按 28 s/次归档实测）')
        return 0
    if not args.yes:
        parser.error('--yes required to move the arm')

    target = load_target()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / 'run.jsonl'
    if STOP_FILE.exists():
        STOP_FILE.unlink()

    print(f"robot {target['user']}@{target['host']}")
    first = run_capture([0] * 6, 'a1_start', timeout=120)
    if not first.get('ok'):
        print('start capture failed:', first)
        return 2
    start_hw = block_state(first['summary'], 'before')['hw']
    start_block = block_state(first['summary'], 'before')
    print(f"start hw={start_hw} block={start_block['center']} s={start_block['pixels']}")
    if not start_block['visible']:
        print('ABORT: red block not visible at start')
        return 3

    stats = {'probes': 0, 'ok': 0, 'lost_block': 0, 'refused': 0, 'skipped': 0}
    started = time.monotonic()
    current_hw = start_hw
    try:
        for index, step in enumerate(plan):
            if STOP_FILE.exists():
                print(f'stop file present, ending before step {index}')
                break
            before = run_capture([0] * 6, f'a1_pre_{index:03d}', timeout=120)
            state = block_state(before['summary'], 'before') if before.get('ok') else {}
            if not state.get('visible'):
                stats['lost_block'] += 1
                print(f"[{index}] block not visible, skip {step.get('tag')}")
                continue
            current_hw = state['hw']
            result = run_capture(step['deltas'], step.get('tag') or f'a1_step_{index:03d}')
            record = {'index': index, **step, 'result_ok': result.get('ok'),
                      'elapsed_s': round(result.get('elapsed_s', 0), 1),
                      'ts': time.strftime('%Y-%m-%dT%H:%M:%S')}
            if result.get('ok'):
                summary = result['summary']
                after = block_state(summary, 'after')
                record.update({'run_dir': result['run_dir'],
                               'hw_before': state['hw'], 'hw_after': after['hw'],
                               'block_before': state, 'block_after': after,
                               'move_status': (summary.get('move') or {}).get('status')})
                if step['kind'] == 'probe':
                    stats['probes'] += 1
                if after['visible'] and state['visible']:
                    stats['ok'] += 1
                if (summary.get('move') or {}).get('status') not in ('CLOSED_LOOP_REACHED', None):
                    stats['refused'] += 1
                current_hw = after['hw'] or state['hw']
            else:
                record['error'] = result
                stats['refused'] += 1
            with open(log_path, 'a', encoding='utf-8') as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + '\n')
                fh.flush()
                os.fsync(fh.fileno())
            done = index + 1
            print(f"[{done}/{len(plan)}] {step.get('tag') or step.get('note')} "
                  f"{record.get('elapsed_s')}s status={record.get('move_status')} "
                  f"block={record.get('block_after', {}).get('center')}")
            if done % 8 == 0:
                back = absolute_return(start_hw, current_hw)
                if any(back):
                    fix = run_capture(back, f'a1_return_{done:03d}', timeout=180)
                    if fix.get('ok'):
                        current_hw = block_state(fix['summary'], 'after')['hw'] or current_hw
                    print(f"   return-to-start {back} -> {current_hw}")
    except KeyboardInterrupt:
        print('interrupted; finishing with a return-to-start')
    finally:
        back = absolute_return(start_hw, current_hw)
        if any(back):
            run_capture(back, 'a1_return_final', timeout=180)
        elapsed = (time.monotonic() - started) / 60
        stats['minutes'] = round(elapsed, 1)
        stats['log'] = str(log_path)
        (out_dir / 'stats.json').write_text(
            json.dumps(stats, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
        print(json.dumps(stats, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
