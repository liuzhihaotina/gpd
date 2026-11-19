#!/usr/bin/env python3
"""Run models/bc_v1_20261101 on the real arm, one supervised step at a time.

Each step: grab a wrist frame over the resident channel, predict 8 future deltas,
show the first one, and on Enter move ID3/ID5/ID6 by it.  The predicted ID1 is
ignored: you close the gripper with ``c``, then the script lifts ID3 -30 and
asks whether the block came up.

Deltas accumulate into an absolute goal driven by ``move_to``, the same way
pure_vision_grasp/scripts/run_policy.py does, so sub-deadband predictions are
not lost.

Keys at each step:
    Enter  execute the predicted step
    a      execute this and every later step without asking (until close/stop)
    c      close the gripper now, lift, label
    q      stop without closing

Usage:
    python3 scripts/run_bc_v1.py --position 位置3          # start from that position's demo start pose
    python3 scripts/run_bc_v1.py                            # start from the current pose
    python3 scripts/run_bc_v1.py --position 位置3 --dry-run # predict only, no motion
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import sys
import time
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PVG = Path('/ws/tools/pure_vision_grasp/scripts')
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(PVG))
from bc_model import ACTION_AXES, load, predict          # noqa: E402
from run_policy import demo_start_pose                    # noqa: E402
from run_recorded_sequence import ENVELOPE, move_to, read_axes  # noqa: E402
from step_client import StepChannel                       # noqa: E402

MODEL = ROOT / 'models/bc_v1_20261101/best_model.pth'
OUT = ROOT / 'data/real_runs'
ARM_AXES = ('3', '5', '6')
MAX_STEP = 30        # per-step clamp on the predicted delta
MIN_ID5 = 405        # depth floor, same as probe_grasp.py --min-id5
CLOSE_TO = 530       # same close target as run_policy.py / dagger_collect.py
LIFT_ID3 = -30       # lift test from scripts/dagger_README.md


def grab(channel, path):
    for _ in range(2):
        reply = channel.call({'cmd': 'rgb', 'quality': 95})
        if reply.get('image_b64'):
            image = Image.open(io.BytesIO(base64.b64decode(reply['image_b64']))).convert('RGB')
            image.save(path)
            return image
        time.sleep(0.3)
    raise RuntimeError(f'no_frame: {reply.get("status")} {reply.get("reason")}')


def ask(prompt):
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return 'q'


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--position', help='位置1 / 位置2 / 位置3: move to its demo start pose first')
    parser.add_argument('--steps', type=int, default=15)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()

    model = load(MODEL)
    run_dir = OUT / f'run_{time.strftime("%Y%m%d_%H%M%S")}'
    (run_dir / 'frames').mkdir(parents=True)
    log = (run_dir / 'steps.jsonl').open('a')
    print(f'模型 {MODEL.relative_to(ROOT)}  输出 {run_dir}  dry_run={args.dry_run}')

    auto = False
    outcome = 'max_steps'
    with StepChannel() as channel:
        if args.position:
            start = demo_start_pose(args.position)
            print(f'走到 {args.position} 示范起点 {start}')
            if not args.dry_run:
                status = move_to(channel, start, chunk=20, sink=None, tolerance=12)
                if status == 'BUS_SILENT':
                    raise SystemExit('!! 总线静默，中止')
        axes, why = read_axes(channel)
        if axes is None:
            raise SystemExit(f'!! 读不到位形：{why}')
        features = channel.call({'cmd': 'features'})
        print(f'起点位形 {axes}  木块 u={features.get("u")} w={features.get("w")}')
        if features.get('u') is None:
            raise SystemExit('!! 视野里没有木块，先摆好再跑')
        goal = {axis: int(axes[axis]) for axis in ARM_AXES}

        for step in range(args.steps):
            axes, why = read_axes(channel)
            if axes is None:
                outcome = 'bus_silent'
                print(f'!! 总线静默：{why}')
                break
            frame_path = run_dir / 'frames' / f'step_{step:02d}.jpg'
            pred = predict(model, grab(channel, frame_path))
            first = dict(zip(ACTION_AXES, pred[0].tolist()))
            total = dict(zip(ACTION_AXES, pred.sum(0).tolist()))
            delta = {axis: max(-MAX_STEP, min(MAX_STEP, first[axis])) for axis in ARM_AXES}
            print(f'[{step:02d}] 位形 3={axes["3"]} 5={axes["5"]} 6={axes["6"]} 1={axes["1"]}  '
                  f'本步 Δ3={delta["3"]:+.1f} Δ5={delta["5"]:+.1f} Δ6={delta["6"]:+.1f}  '
                  f'(8步合计 Δ3={total["3"]:+.0f} Δ5={total["5"]:+.0f} Δ6={total["6"]:+.0f}, '
                  f'ID1 预测 {first["1"]:+.1f} 不执行)', flush=True)
            row = {'step': step, 'axes_before': axes, 'frame': frame_path.name,
                   'pred': [[round(v, 2) for v in r] for r in pred.tolist()],
                   'pred_axes': list(ACTION_AXES)}

            key = '' if auto else ask('  回车=执行  a=之后全自动  c=闭爪  q=停 > ')
            if key == 'a':
                auto = True
            if key in ('c', 'q'):
                outcome = 'close' if key == 'c' else 'stopped'
                log.write(json.dumps(row, ensure_ascii=False) + '\n')
                break

            for axis in ARM_AXES:
                goal[axis] += delta[axis]
                low, high = ENVELOPE[axis]
                goal[axis] = max(low, min(high, goal[axis]))
            goal['5'] = max(goal['5'], MIN_ID5)
            target = {axis: int(round(goal[axis])) for axis in ARM_AXES}
            row['target'] = target
            if not args.dry_run:
                row['status'] = move_to(channel, target, chunk=20, sink=None)
                if row['status'] == 'BUS_SILENT':
                    outcome = 'bus_silent'
                    log.write(json.dumps(row, ensure_ascii=False) + '\n')
                    print('!! 总线静默，中止')
                    break
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
            log.flush()

        if outcome == 'max_steps' and not args.dry_run:
            if ask(f'跑满 {args.steps} 步。c=闭爪  其他=不闭 > ') == 'c':
                outcome = 'close'

        result = {'outcome': outcome, 'dry_run': args.dry_run}
        if outcome == 'close' and not args.dry_run:
            reply = channel.call({'cmd': 'open', 'to': CLOSE_TO, 'tolerance': 16})
            result['id1_after_close'] = (reply.get('after') or {}).get('1')
            print(f'闭爪 → ID1={result["id1_after_close"]}（503–508 平面、494–500 棱边、≥510 空夹）')
            channel.call({'cmd': 'apply', 'deltas': {'3': LIFT_ID3}})
            result['success'] = ask('抬升后木块跟着起来了吗？y/n > ') == 'y'
        grab(channel, run_dir / 'final.jpg')
        axes, _ = read_axes(channel)
        result['final_axes'] = axes
        (run_dir / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=1))
        print(f'结果 {result}')
    log.close()
    print(f'记录在 {run_dir}')


if __name__ == '__main__':
    main()
