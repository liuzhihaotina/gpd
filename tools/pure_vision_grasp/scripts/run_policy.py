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
from load_dataset import action_vector, obs_vector        # noqa: E402
from run_recorded_sequence import move_to, read_axes      # noqa: E402
from step_client import StepChannel                       # noqa: E402
from train_bc import AXES, DELTA_SCALE, Policy            # noqa: E402
from train_cnn_policy import ImagePolicy                  # noqa: E402
from img_dataset import CROP_TOP, OUT_H, OUT_W, encode    # noqa: E402

ARM_AXES = ('3', '4', '5', '6')   # default; checkpoints may declare their own
OUT = Path('/ws/tools/pure_vision_grasp/data/policy_runs')


def demo_start_pose(position):
    """Median first-pose axes across that position's successful episodes.

    The policy was trained on episodes that all start from the same pose, and the
    observation contains the current pose and image features.  Starting 17 pulses
    away (ID4 824 vs 834-841 on 2026-10-29 23:07) pushed the input out of the
    cluster it saw in training, and the policy then emitted another position's
    trajectory.
    """
    import json, glob
    import statistics
    rows = []
    for path in glob.glob(f'/ws/tools/pure_vision_grasp/data/抓取红木块序列集合/{position}/'
                          '采集_*/episodes/*/steps.jsonl'):
        for line in open(path):
            if '"snapshot"' in line:
                snap = json.loads(line)
                if snap.get('axes'):
                    rows.append(snap['axes'])
                break
    if not rows:
        raise SystemExit(f'找不到 {position} 的示范起始位形')
    return {int(k): int(statistics.median(r[k] for r in rows))
            for k in ('2', '3', '4', '5', '6')}


def load_model(path):
    blob = torch.load(path, weights_only=False)
    # Policy reads the module-global OBS_DIM at construction time; set it from the
    # checkpoint so a 16-dim model (obs + previous action) is built with 16 inputs.
    if blob.get('kind') == 'cnn':
        # scalar count = head input width - pooled feature width; recover it from
        # the checkpoint so --no-step / --pose variants load without a flag.
        width = int(blob.get('width', 8))
        head_in = blob['state_dict']['head.0.weight'].shape[1]
        scalar_dim = head_in - width * 4 - 2   # -2 = soft-argmax (x, y)
        model = ImagePolicy(scalars=scalar_dim, width=width)
        model.load_state_dict(blob['state_dict'])
        model.eval()
        model.kind = 'cnn'
        model.mode = blob.get('mode', 'delta')
        model.scalar_dim = scalar_dim
        model.gain = float(blob.get('gain', 0.4))
        model.tol = blob.get('tol') or {'3': 10, '4': 12, '5': 15, '6': 10}
        model.calib = blob.get('calib')
        return model
    import train_bc
    train_bc.OBS_DIM = int(blob.get('obs_dim', 11))
    # checkpoints trained before ID2 joined the action space have 4+1 outputs
    train_bc.OUT_DIM = blob['state_dict']['net.4.weight'].shape[0]
    model = Policy()
    model.load_state_dict(blob['state_dict'])
    model.eval()
    model.kind = 'mlp'
    model.axes = tuple(blob.get('axes') or ARM_AXES)
    model.mode = blob.get('mode', 'delta')
    model.gain = float(blob.get('gain', 0.4))
    model.tol = blob.get('tol') or {'3': 10, '4': 12, '5': 15, '6': 10}
    model.wants_prev_action = bool(blob.get('prev_action'))
    return model


def grab_image(channel, cache_dir):
    """Pull one wrist frame over the control channel and encode it like the
    dataset does (2x75x160: grayscale + red).  Falls back to save_frame so the
    script also works against an older server that has no ``rgb`` command."""
    import base64
    import io
    import numpy as np
    from PIL import Image
    reply = channel.call({'cmd': 'rgb', 'quality': 85})
    if reply.get('image_b64'):
        raw = base64.b64decode(reply['image_b64'])
        image = Image.open(io.BytesIO(raw)).convert('RGB')
        path = Path(cache_dir) / f'frame_{time.strftime("%H%M%S_")}{int(time.time() * 1000) % 1000}.png'
        path.parent.mkdir(parents=True, exist_ok=True)
        image.save(path)
    else:
        saved = channel.call({'cmd': 'save_frame', 'path': '/tmp/policy_frame.png'})
        if not saved.get('ok'):
            raise RuntimeError('no_frame:' + str(saved.get('reason')))
        raise RuntimeError('server 没有 rgb 命令，需要重装 resident_step_server.py')
    return encode(path), path


def snapshot(channel, step_index, with_features=True):
    """Build the observation exactly like the training loader does.

    ``features`` costs 195 ms (red-block + fingertip detection); ``rgb`` costs 22 ms.
    The CNN reads the picture itself, so it skips the detector entirely.
    """
    features = channel.call({'cmd': 'features'}) if with_features else {}
    axes, why = read_axes(channel)
    if axes is None:
        raise RuntimeError('bus_silent:' + str(why))
    record = {'u': features.get('u'), 'v': features.get('v'),
              'y_top': features.get('y_top'), 'w': features.get('w'),
              's': features.get('s'), 'du': features.get('du'),
              'dv': features.get('dv'), 'axes': axes}
    return record, features


def predict_image(model, image, step_index, prev_action=None, pose=None):
    """CNN path: image tensor + the scalar vector the checkpoint was trained with.

    Three variants exist: previous action only (4), plus step (5), plus current
    pose (9).  The step counter is the dangerous one: it lets the network memorise
    "at step 4 move +12" and ignore the picture (measured 2026-10-30 -- shifting
    the image 20 px changed nothing).
    """
    import numpy as np
    prev = [float((prev_action or {}).get(a, 0)) / 100.0
            for a in getattr(model, 'axes', ARM_AXES)]
    dim = getattr(model, 'scalar_dim', 5)
    values = []
    if dim in (5, 9):
        values.append(min(step_index, 40) / 40.0)
    values += prev
    if dim in (8, 9):
        values += [float((pose or {}).get(a, 0)) / 1000.0 for a in ARM_AXES]
    tensor = torch.from_numpy(np.ascontiguousarray(image, dtype=np.float32) / 255.0).unsqueeze(0)
    scalars = torch.tensor(values[:dim], dtype=torch.float32).unsqueeze(0)
    with torch.no_grad():
        out = model(tensor, scalars)[0]
    deltas = {axis: float(out[i]) * DELTA_SCALE for i, axis in enumerate(AXES)}
    return deltas, float(out[len(AXES)])


def predict_residual(model, image, step_index, prev_action, axes):
    """Residual model: output = remaining distance to the grasp pose (pulse).

    The executor then walks a fraction of it, so a small or late prediction can no
    longer leave the arm short the way an accumulated delta did (2026-10-30: 16
    steps asked -92 of the 141 pulse needed and the arm hovered 57 pulse high).
    """
    import numpy as np
    prev = [float((prev_action or {}).get(a, 0)) / 100.0
            for a in getattr(model, 'axes', ARM_AXES)]
    dim = getattr(model, 'scalar_dim', 4)
    values = prev + ([float((axes or {}).get(a, 0)) / 1000.0 for a in ARM_AXES]
                     if dim >= 8 else [])
    if getattr(model, 'kind') == 'cnn':
        tensor = torch.from_numpy(np.ascontiguousarray(image, np.float32) / 255.0).unsqueeze(0)
        with torch.no_grad():
            out = model(tensor, torch.tensor([values[:dim]], dtype=torch.float32))[0]
    else:
        with torch.no_grad():
            out = model(torch.tensor([values[:dim]], dtype=torch.float32))[0]
    calib = getattr(model, 'calib', None)
    remaining = {}
    for i, axis in enumerate(AXES):
        value = float(out[i]) * 100
        if calib:
            a, b = calib[i]
            value = a * value + b
        remaining[axis] = value
    return remaining, float(out[len(AXES)])


def predict(model, record, step_index, prev_action=None):
    obs = obs_vector(record, step_index)
    if getattr(model, 'wants_prev_action', False):
        obs = obs + action_vector(prev_action, getattr(model, 'axes', None))
    vector = torch.tensor(obs, dtype=torch.float32).unsqueeze(0)
    with torch.no_grad():
        out = model(vector)[0]
    axes = list(getattr(model, 'axes', AXES))
    deltas = {axis: float(out[i]) * DELTA_SCALE for i, axis in enumerate(axes)}
    close = float(out[len(axes)])
    return deltas, close


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default='data/bc_v1/model.pt')
    parser.add_argument('--steps', type=int, default=20)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--start-pose', action='store_true',
                        help='先走到本位置示范的起点位形，再开始跑策略')
    parser.add_argument('--position', default=None,
                        help='配合 --start-pose，如 位置3')
    parser.add_argument('--max-step', type=float, default=40.0,
                        help='单步单轴最大 pulse。2026-10-31 实测 v15 在自相矛盾的观测上'
                             '一步给出 Δ5=−126 直接压到桌面；这里只限幅、不反向，'
                             '所以不会出现"限幅把命令变成后退"的问题')
    parser.add_argument('--close-at', type=float, default=0.5,
                        help='close when the model close logit exceeds this')
    args = parser.parse_args(argv)

    model = load_model(args.model)
    axes = list(getattr(model, 'axes', ARM_AXES))
    print(f'动作轴: {axes}')
    stamp = time.strftime('%Y%m%d_%H%M%S')
    run_dir = OUT / f'run_{stamp}'
    run_dir.mkdir(parents=True, exist_ok=True)
    log = (run_dir / 'steps.jsonl').open('a')
    print(f'模型={args.model}  输出目录={run_dir}  dry_run={args.dry_run}')

    with StepChannel() as channel:
        if args.start_pose:
            if not args.position:
                parser.error('--start-pose 需要 --position 位置N')
            start = demo_start_pose(args.position)
            print('先走到示范起点:', start, flush=True)
            reply = channel.call({'cmd': 'state'})
            move_to(channel, start, chunk=20, sink=None, tolerance=12)
            print('起点到位:', channel.call({'cmd': 'state'})['axes'], flush=True)
        # The policy emits per-step increments.  Executing them one by one loses
        # whatever the executor skips (a 1-10 pulse request is inside the servo
        # deadband, and move_to's tolerance drops it), so the intended reach never
        # happens: on 2026-10-29 23:05 ID4 was asked +1.1/+0.4/+10.4/... and never
        # moved at all, ending 43 pulse short.  Accumulate them into an absolute
        # goal instead; the goal keeps advancing until it is worth moving.
        goal = None
        last_action = {}
        still_streak = 0
        for step in range(args.steps):
            is_cnn = getattr(model, 'kind', 'mlp') == 'cnn'
            record, features = snapshot(channel, step, with_features=not is_cnn)
            image = None
            if is_cnn:
                image, image_path = grab_image(channel, run_dir / 'frames')
                row_image = str(image_path.relative_to(run_dir))
            else:
                row_image = None
            residual = None
            if getattr(model, 'mode', 'delta') == 'residual':
                residual, close = predict_residual(model, image, step, last_action,
                                                   record['axes'])
                gain = getattr(model, 'gain', 0.4)
                deltas = {axis: residual[axis] * gain for axis in residual}
                arrived = all(abs(residual[axis]) <= model.tol.get(axis, 15)
                              for axis in residual)
                if arrived:
                    close = max(close, 1.0)
                print(f'  剩余量: ' + '  '.join(f'ID{a}={residual[a]:+6.1f}' for a in ARM_AXES)
                      + f'  → 本步走 {gain:.0%}   arrived={arrived}', flush=True)
            elif is_cnn:
                deltas, close = predict_image(model, image, step, last_action)
            else:
                deltas, close = predict(model, record, step, last_action)
            raw = dict(deltas)
            capped = {axis: max(-args.max_step, min(args.max_step, v)) for axis, v in deltas.items()}
            if capped != {k: v for k, v in deltas.items()}:
                print('  限幅：' + '  '.join(f'{a}:{deltas[a]:+.0f}→{capped[a]:+.0f}'
                                              for a in deltas if capped[a] != deltas[a]))
            out_of_distribution = sum(1 for a in deltas if abs(deltas[a]) > 2 * args.max_step)
            if out_of_distribution:
                still_streak += 1
            else:
                still_streak = 0
            if still_streak >= 3:
                print('  !! 连续 3 步预测幅度超过限幅的 2 倍，观测超出训练分布，中止本集')
                log.write(json.dumps({'step': step, 'aborted': 'out_of_distribution'},
                                     ensure_ascii=False) + '\n')
                break
            deltas = capped
            last_action = dict(deltas)
            if close > args.close_at:
                last_action = dict(deltas, **{'1': 1})
            print(f'[{step:02d}] 位形 {record["axes"]}  '
                  f'预测 Δ3={deltas["3"]:+.1f} Δ4={deltas["4"]:+.1f} '
                  f'Δ5={deltas["5"]:+.1f} Δ6={deltas["6"]:+.1f}  close={close:+.2f}',
                  flush=True)
            row = {'step': step, 'axes_before': record['axes'], 'image': row_image,
                   'goal': {str(k): v for k, v in (goal or {}).items()},
                   'u': record['u'], 'v': record['v'], 'y_top': record['y_top'],
                   'w': record['w'], 'du': record['du'], 'dv': record['dv'],
                   'predicted': {k: round(v, 2) for k, v in deltas.items()},
                   'residual': {k: round(v, 1) for k, v in (residual or {}).items()},
                   'close_logit': round(close, 3)}

            if close > args.close_at:
                print('  模型要求闭合 → 松爪到闭合')
                if not args.dry_run:
                    reply = channel.call({'cmd': 'open', 'to': 530, 'tolerance': 16})
                    row['close'] = {'status': reply['status'],
                                    'id1': (reply.get('after') or {}).get('1')}
                log.write(json.dumps(row, ensure_ascii=False) + '\n')
                break

            if goal is None:
                goal = {int(axis): int(record['axes'][axis]) for axis in axes}
            target = {}
            for axis in axes:
                goal[int(axis)] = max(0, min(1000, goal[int(axis)] + deltas[axis]))
                target[int(axis)] = int(round(goal[int(axis)]))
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
