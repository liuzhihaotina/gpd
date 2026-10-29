#!/usr/bin/env python3
"""Closed-loop verification: let the trained BC policy drive the real arm once.

Why this exists
---------------
Offline metrics cannot prove the policy is *executable*: they only compare pulse
numbers on recorded data.  This script runs the policy on the arm, one predicted
segment at a time, and records what actually happened.

How a step is executed
----------------------
The model was trained on pose-level segments, so its output is a macro delta
(commanded sums, which in the recordings were inflated by retries).  Executing
those numbers blindly would overshoot, so each prediction becomes an **absolute
target** ``current + delta`` and is driven with the same chunked, stall-aware
``move_to`` the recorder uses.  When the model asks to close, the gripper is the
last thing to move.

Safety: pose envelope, per-chunk cap, deadband detection, stall lock — identical
to the collection path.  ``--dry-run`` predicts and prints without moving.

Usage
-----
    python3 scripts/run_policy.py --model data/bc_v1/model.pt --dry-run
    python3 scripts/run_policy.py --model data/bc_v1/model.pt
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from load_dataset import obs_vector                      # noqa: E402
from run_recorded_sequence import move_to, read_axes      # noqa: E402
from step_client import StepChannel                       # noqa: E402
from train_bc import AXES, DELTA_SCALE, Policy            # noqa: E402

ARM_AXES = ('3', '4', '5', '6')
OUT = Path('/ws/tools/pure_vision_grasp/data/policy_runs')


def load_model(path):
    blob = torch.load(path, weights_only=False)
    model = Policy()
    model.load_state_dict(blob['state_dict'])
    model.eval()
    return model


def snapshot(channel, step_index):
    """Build the observation exactly like the training loader does."""
    features = channel.call({'cmd': 'features'})
    axes, why = read_axes(channel)
    if axes is None:
        raise RuntimeError('bus_silent:' + str(why))
    record = {'u': features.get('u'), 'v': features.get('v'),
              'y_top': features.get('y_top'), 'w': features.get('w'),
              's': features.get('s'), 'du': features.get('du'),
              'dv': features.get('dv'), 'axes': axes}
    return record, features


def predict(model, record, step_index):
    vector = torch.tensor(obs_vector(record, step_index), dtype=torch.float32).unsqueeze(0)
    with torch.no_grad():
        out = model(vector)[0]
    deltas = {axis: float(out[i]) * DELTA_SCALE for i, axis in enumerate(AXES)}
    close = float(out[len(AXES)])
    return deltas, close


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default='data/bc_v1/model.pt')
    parser.add_argument('--steps', type=int, default=12)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--close-at', type=float, default=0.5,
                        help='close when the model close logit exceeds this')
    args = parser.parse_args(argv)

    model = load_model(args.model)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    run_dir = OUT / f'run_{stamp}'
    run_dir.mkdir(parents=True, exist_ok=True)
    log = (run_dir / 'steps.jsonl').open('a')
    print(f'模型={args.model}  输出目录={run_dir}  dry_run={args.dry_run}')

    with StepChannel() as channel:
        for step in range(args.steps):
            record, features = snapshot(channel, step)
            deltas, close = predict(model, record, step)
            print(f'[{step:02d}] 位形 {record["axes"]}  '
                  f'预测 Δ3={deltas["3"]:+.1f} Δ4={deltas["4"]:+.1f} '
                  f'Δ5={deltas["5"]:+.1f} Δ6={deltas["6"]:+.1f}  close={close:+.2f}',
                  flush=True)
            row = {'step': step, 'axes_before': record['axes'],
                   'u': record['u'], 'v': record['v'], 'y_top': record['y_top'],
                   'w': record['w'], 'du': record['du'], 'dv': record['dv'],
                   'predicted': {k: round(v, 2) for k, v in deltas.items()},
                   'close_logit': round(close, 3)}

            if close > args.close_at:
                print('  模型要求闭合 → 松爪到闭合')
                if not args.dry_run:
                    reply = channel.call({'cmd': 'open', 'to': 530, 'tolerance': 16})
                    row['close'] = {'status': reply['status'],
                                    'id1': (reply.get('after') or {}).get('1')}
                log.write(json.dumps(row, ensure_ascii=False) + '\n')
                break

            target = {}
            for axis in ARM_AXES:
                want = int(record['axes'][axis]) + int(round(deltas[axis]))
                target[int(axis)] = max(0, min(1000, want))
            if args.dry_run:
                row['target'] = {str(k): v for k, v in target.items()}
            else:
                status = move_to(channel, target, chunk=20, sink=None)
                row['target'] = {str(k): v for k, v in target.items()}
                row['status'] = status
                if status == 'BUS_SILENT':
                    row['aborted'] = 'bus_silent'
                    log.write(json.dumps(row, ensure_ascii=False) + '\n')
                    print('!! 总线静默，中止')
                    break
            log.write(json.dumps(row, ensure_ascii=False) + '\n')

        # 结束时留一张图和位形，交给判定脚本
        channel.call({'cmd': 'save_frame', 'path': str(run_dir / 'final.png')})
        axes, _ = read_axes(channel)
        (run_dir / 'final.json').write_text(json.dumps(
            {'axes': axes, 'at': time.strftime('%Y-%m-%d %H:%M:%S')},
            ensure_ascii=False, indent=1))
        print('结束位形:', axes)
    log.close()
    print(f'日志：{run_dir}/steps.jsonl')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
