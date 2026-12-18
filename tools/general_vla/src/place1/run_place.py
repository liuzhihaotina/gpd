#!/usr/bin/env python3
"""place1/2000 placement runner: model-only pick -> carry -> release -> stop.

No old close probe / close correction / place_back / servo logic.  The policy supplies
each next absolute target; this wrapper clamps, executes, logs, and stops on release or
safety event.  Arm motion requires an explicit --run (dry-run never moves).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
WS = HERE.parents[3]                         # /home/dir/ws
DG = WS / 'tools/diffusion_grasp'
sys.path.insert(0, str(DG / 'scripts'))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import run_v2 as rv                           # noqa: E402  (helpers only; never calls its main)

PROMPT = 'put the red block on the left side of the green block'
ORDER = ('2', '3', '4', '5', '6', '1')
AXES = ('1', '2', '3', '4', '5', '6')


def pose_int(axes):
    return {str(k): int(round(float(v))) for k, v in axes.items()}


def state6(axes):
    return np.array([float(axes[k]) / 1000.0 for k in ORDER], np.float32)


def camera_obs(channel, run_dir, step):
    """Capture separate wrist / external / depth-RGB frames; never substitute wrist."""
    frames = run_dir / 'frames'
    wrist_img = rv.grab(channel, frames / f'{step:02d}.jpg')
    wrist = np.asarray(wrist_img.convert('RGB'), dtype=np.uint8)
    ext_path = frames / f'{step:02d}_ext.jpg'
    depth_npz = frames / f'{step:02d}_depth.npz'
    ext = rv.grab_ext(ext_path, depth_target=depth_npz)
    if ext is None or not Path(ext).is_file():
        raise RuntimeError('external D435i frame missing')
    high = np.asarray(Image.open(ext).convert('RGB'), dtype=np.uint8)
    depth_rgb_path = Path(str(depth_npz).replace('.npz', '_rgb.png'))
    if not depth_rgb_path.is_file():
        raise RuntimeError('depth-RGB frame missing')
    depth_rgb = np.asarray(Image.open(depth_rgb_path).convert('RGB'), dtype=np.uint8)
    if min(float(high.mean()), float(depth_rgb.mean()), float(wrist.mean())) < 4.0:
        raise RuntimeError('black camera frame')
    # place1 export stores depth encoded RGB at the wrist frame size (640x400);
    # match that at inference so the model's aspect/padding transform is identical.
    if depth_rgb.shape[:2] != (400, 640):
        depth_rgb = np.asarray(Image.fromarray(depth_rgb).resize((640, 400), Image.BILINEAR), dtype=np.uint8)
    return {'cam_high': high, 'cam_left_wrist': wrist, 'cam_right_wrist': depth_rgb}


def infer(remote, images, axes, prompt):
    obs = {'images': images, 'joint_state': state6(axes), 'prompt': prompt}
    out = remote.infer(obs)
    actions = np.asarray(out['actions'], dtype=np.float64)
    if actions.ndim != 2 or actions.shape[0] < 1 or actions.shape[1] < 6:
        raise RuntimeError(f'bad action shape {actions.shape}')
    actions = actions[:, :6] * 1000.0
    if not np.isfinite(actions).all() or not np.any(np.abs(actions) > 1e-6):
        raise RuntimeError('policy returned non-finite or all-zero actions')
    return actions


def guarded_target(axes, planned, cap=rv.CAP, z_min_mm=12.0):
    """Clamp proposed absolute targets, cap per-step delta, enforce FK floor."""
    axes = pose_int(axes)
    deltas = {k: float(planned[k]) - float(axes[k]) for k in ('2', '3', '4', '5', '6')}
    capped = {k: max(-float(cap[k]), min(float(cap[k]), deltas[k])) for k in deltas}
    target = dict(axes)
    for k in ('2', '3', '4', '5', '6'):
        lo, hi = rv.ENVELOPE[k]
        target[k] = int(round(max(lo, min(hi, int(axes[k]) + capped[k]))))
    target['1'] = int(round(max(rv.ID1_RANGE[0], min(rv.ID1_RANGE[1], float(planned['1'])))))

    def tip_z(pose):
        try:
            return float(rv.K.fk(pose)[2]) * 1000.0
        except Exception:
            return None
    z = tip_z({**axes, **target})
    if z is not None and z < z_min_mm:
        for _ in range(12):
            target['5'] = min(rv.ENVELOPE['5'][1], target['5'] + 10)
            z = tip_z({**axes, **target})
            if z is None or z >= z_min_mm:
                break
    if z is not None and z < z_min_mm:
        raise RuntimeError(f'FK tip z {z:.1f} mm < {z_min_mm} mm; move refused')
    return target


def release_state(axes, close_seen, peak_id1, prev_low):
    """Same sustained-release rule as annotation: >=30 below grip peak for two samples."""
    if not close_seen:
        return False, prev_low
    v = float(axes['1'])
    low = v <= peak_id1 - 30.0
    released = bool(low and prev_low)
    return released, bool(low)


def save_result(run_dir, data):
    (run_dir / 'result.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--server', default='127.0.0.1:18001')
    ap.add_argument('--prompt', default=PROMPT)
    ap.add_argument('--steps', type=int, default=60)
    ap.add_argument('--chunk', type=int, default=1)
    ap.add_argument('--yes', action='store_true', help='execute steps without Enter confirmation')
    ap.add_argument('--run', action='store_true', help='allow physical arm motion (required unless --dry-run)')
    ap.add_argument('--dry-run', action='store_true', help='read camera/state and plan, do not move')
    ap.add_argument('--no-home', action='store_true', help='do not command HOME before planning')
    ap.add_argument('--accum-min', type=float, default=8.0,
                    help='minimum accumulated joint delta (pulse) before applying a move')
    ap.add_argument('--z-min-mm', type=float, default=12.0)
    ap.add_argument('--out-root', type=Path, default=DG / 'data/place_eval')
    ap.add_argument('--allow-reuse-ext', action='store_true',
                    help='allow last external frame if this step misses (default: abort)')
    args = ap.parse_args()
    if args.chunk != 1:
        raise SystemExit('first implementation executes one predicted target per inference; use --chunk 1')
    if args.dry_run and args.yes:
        raise SystemExit('--dry-run and --yes are mutually exclusive')
    if not args.dry_run and not args.run:
        raise SystemExit('refusing to move: pass --run in addition to --server')
    run_dir = args.out_root / time.strftime('%Y%m%d_%H%M%S')
    (run_dir / 'frames').mkdir(parents=True)
    log = (run_dir / 'steps.jsonl').open('a')
    result = {'prompt': args.prompt, 'server': args.server, 'dry_run': args.dry_run,
              'outcome': 'aborted', 'steps': 0, 'close_seen': False, 'released': False}
    print(f'place runner -> {run_dir}', flush=True)
    try:
        host, _, port = args.server.partition(':')
        remote = rv.open_remote(host, int(port), timeout_s=120.0)
        # Warm the JIT with a valid-shaped observation before any arm motion.
        zeros = {'images': {k: np.zeros(shape, np.uint8) for k, shape in (
                    ('cam_high', (480, 848, 3)), ('cam_left_wrist', (400, 640, 3)),
                    ('cam_right_wrist', (400, 640, 3)))},
                 'joint_state': np.zeros(6, np.float32), 'prompt': 'warmup'}
        try:
            remote.infer(zeros)
        except Exception as exc:  # warmup failure is not fatal until real inference
            print(f'warmup inference: {type(exc).__name__}: {exc}', flush=True)
        with rv.StepChannel() as channel:
            axes, why = rv.read_axes(channel)
            if axes is None:
                raise RuntimeError(f'cannot read initial axes: {why}')
            axes = pose_int(axes)
            print('initial axes', axes, flush=True)
            if not args.no_home and not args.dry_run:
                # Safe HOME: open first, then gentle HOME; only before episode starts.
                channel.call({'cmd': 'open', 'to': int(rv.HOME['1']), 'tolerance': 16})
                got_home = rv.home_fast(channel, tol=20, attempts=2)
                if got_home is None:
                    raise RuntimeError('HOME bus silent')
                axes = pose_int(rv.read_axes(channel)[0])
            close_seen = False
            peak_id1 = -1.0
            prev_low = False
            pending = {k: 0.0 for k in ('2', '3', '4', '5', '6')}
            released = False
            last_ext = None
            steps = 0
            for step in range(args.steps):
                axes = pose_int(rv.read_axes(channel)[0])
                steps = step + 1
                images = camera_obs(channel, run_dir, step)
                actions = infer(remote, images, axes, args.prompt)
                row = {'step': step, 'axes_before': axes,
                       'planned_abs': [[round(float(x), 1) for x in r] for r in actions[:3]],
                       'planned_step0': [round(float(x), 1) for x in actions[0]],
                       'id1': axes['1'], 'id1_peak': peak_id1}
                if args.dry_run:
                    print(f'[{step:02d}] DRY RUN axes={axes} planned0={row["planned_step0"]}', flush=True)
                    log.write(json.dumps(row, ensure_ascii=False) + '\n')
                    log.flush()
                    result.update(outcome='dry_run', result_frames=steps, last_axes=axes)
                    break
                planned = {k: float(actions[0][ORDER.index(k)]) for k in ('1', '2', '3', '4', '5', '6')}
                # ID1 absolute target; joints go through small-delta accumulation.
                move = {}
                for k in ('2', '3', '4', '5', '6'):
                    desired = planned[k]
                    lo, hi = rv.ENVELOPE[k]
                    desired = max(lo, min(hi, desired))
                    pending[k] += desired - axes[k]
                    if abs(pending[k]) >= args.accum_min:
                        # convert accumulated pending into target relative to current
                        move[k] = axes[k] + pending[k]
                target = {k: axes[k] for k in AXES}
                for k, v in move.items():
                    target[k] = int(round(v))
                # ID1: only act when the policy asks >5 pulses from current readback.
                want1 = max(rv.ID1_RANGE[0], min(rv.ID1_RANGE[1], int(round(planned['1']))))
                if abs(want1 - axes['1']) > 5:
                    target['1'] = want1
                target = guarded_target(axes, target, z_min_mm=args.z_min_mm)
                # Never accept a move that does not actually change anything.
                changed = any(target[k] != axes[k] for k in ('2', '3', '4', '5', '6')) or \
                          abs(target['1'] - axes['1']) > 5
                row['target'] = target
                if changed:
                    if not args.yes:
                        ans = input('Enter=execute / q=stop > ').strip().lower()
                        if ans == 'q':
                            result['outcome'] = 'stopped'
                            break
                    pose_move = {k: target[k] for k in ('2', '3', '4', '5', '6') if target[k] != axes[k]}
                    if pose_move:
                        status = rv.move_to(channel, pose_move, tolerance=8, chunk=20)
                        row['status'] = status
                        if status == 'BUS_SILENT':
                            result['outcome'] = 'bus_silent'
                            break
                        for k in pose_move:
                            pending[k] = 0.0
                    else:
                        row['status'] = 'ALREADY_THERE'
                    if target.get('1', axes['1']) != axes['1']:
                        ch = channel.call({'cmd': 'open', 'to': int(target['1']), 'tolerance': 16})
                        print(f'  ID1 {axes["1"]} -> {ch.get("after")}', flush=True)
                else:
                    row['status'] = 'accumulating'
                # update phase state from readback
                after = pose_int(rv.read_axes(channel)[0])
                if after['1'] >= 450:
                    close_seen = True
                if close_seen:
                    peak_id1 = max(peak_id1, float(after['1']))
                released, new_low = release_state(after, close_seen, peak_id1,
                                                   prev_low)
                prev_low = new_low
                row.update(axes_after=after, close_seen=close_seen,
                           peak_id1=peak_id1, released=released)
                log.write(json.dumps(row, ensure_ascii=False) + '\n')
                log.flush()
                result.update(outcome='released' if released else 'running', steps=steps,
                              close_seen=close_seen, released=released, last_axes=after)
                print(f'[{step:02d}] axes {after} target {target} close={close_seen} '
                      f'peak={peak_id1:.0f} released={released}', flush=True)
                if released:
                    break
            save_result(run_dir, result)
            print('RESULT', json.dumps(result, ensure_ascii=False), flush=True)
            print('run dir:', run_dir, flush=True)
    except KeyboardInterrupt:
        result['outcome'] = 'interrupted'
        save_result(run_dir, result)
        print('\\ninterrupted; arm left where it was', flush=True)
    except Exception as exc:  # keep record; do not move arm after failure
        result['outcome'] = 'error'
        result['error'] = f'{type(exc).__name__}: {exc}'
        save_result(run_dir, result)
        print(f'ERROR {result["error"]}', flush=True)
        raise
    finally:
        log.close()


if __name__ == '__main__':
    main()
