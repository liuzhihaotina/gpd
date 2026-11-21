#!/usr/bin/env python3
"""Does the policy plan the same CLOSE HEIGHT as the demonstration?

    python3 eval_close_height.py --ckpt <ckpt> --data <episodes> [--limit N] [--config train_ours_ft]

Our main failure mode is not "cannot reach the object" but "closes too low / too high": on
2026-11-21 the plan put the tip at z = -15..10 mm against demonstrations at 31 mm, which either
presses the table or closes in the air above a 30 mm block. Joint-space MAE cannot see that,
because ID3/ID4/ID5 trade off freely; the tool point z can.

For every episode: walk the RECORDED states (teacher forcing) and ask the policy for its next
pose at each step. The policy's close step is the first one where it raises ID1 by >30 pulses.
Compare its tool-point z there with the z where the robot ACTUALLY closed (the last recorded
step - the run stops recording when the jaws close). Prints the distribution, how many episodes
are off by >12 mm, and in which direction.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import arm_kinematics as K                               # noqa: E402

ORDER = ("2", "3", "4", "5", "6", "1")
PROMPT = "grasp the object on the table"


def z_of(pose: dict) -> float:
    """Tool-point height (mm) of a joint pose."""
    return K.fk({k: float(pose[k]) for k in '123456'})[2] * 1000.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--data', type=Path, default=Path('/root/autodl-tmp/sla/dg/eval_episodes'))
    ap.add_argument('--config', default='train_ours_ft')
    ap.add_argument('--limit', type=int)
    ap.add_argument('--label', default='')
    args = ap.parse_args()

    from openpi.training import config as _config
    from openpi.policies import policy_config
    cfg = _config.get_config(args.config)
    policy = policy_config.create_trained_policy(cfg, args.ckpt,
                                                 repack_transforms=cfg.data.repack_transforms)

    rows = list(csv.DictReader((args.data / 'index.csv').open()))
    if args.limit:
        rows = rows[:args.limit]

    errs, det = [], []
    for r in rows:
        ep = args.data / r['id']
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        if len(steps) < 3:
            continue
        def infer(step):
            img = np.asarray(Image.open(ep / 'frames' / step['frame']).convert('RGB'))
            ext_name = step.get('image_ext') or step.get('frame_ext')
            ext = ep / 'frames' / ext_name if ext_name else None
            high = (np.asarray(Image.open(ext).convert('RGB'))
                    if ext is not None and ext.exists() else np.zeros((480, 848, 3), np.uint8))
            obs = {
                'observation.images.cam_high': high,
                'observation.images.cam_left_wrist': img,
                'observation.images.cam_right_wrist': img,
                'observation.state': np.array([float(step['axes'][k]) / 1000.0 for k in ORDER],
                                              np.float32),
                'action': np.zeros((50, 6), np.float32),
                'prompt': PROMPT,
            }
            return np.asarray(policy.infer(obs)['actions'])[0] * 1000.0

        pred_pose, closed = None, False
        for st in steps:
            act = infer(st)
            pose = {k: float(act[i]) for i, k in enumerate(ORDER)}
            if act[5] - float(st['axes']['1']) > 30:      # the policy wants to close here
                pred_pose, closed = pose, True
                break
            pred_pose = pose
        if pred_pose is None:
            continue
        true_pose = steps[-1]['axes']                     # the run stops recording at the close
        zp, zt = z_of(pred_pose), z_of(true_pose)
        errs.append(zp - zt)
        det.append((r['id'], r['object'], zp, zt))
        print(f"{r['id'][-6:]} {r['object'][:18]:18s} 计划闭爪 z {zp:6.1f}  实际闭爪 z {zt:6.1f}  "
              f"差 {zp - zt:+6.1f} mm{'' if closed else '  (模型未主动闭爪)'}", flush=True)

    if not errs:
        raise SystemExit('没有可用样本')
    e = np.array(errs)
    print()
    print(f'样本 {len(e)} 集  {args.label}')
    print(f'  偏差(计划-示范) 中位 {np.median(e):+.1f}  平均 {e.mean():+.1f}  10-90% '
          f'{np.percentile(e, 10):+.1f} .. {np.percentile(e, 90):+.1f} mm')
    print(f'  |偏差| > 12 mm 的集: {int((np.abs(e) > 12).sum())} / {len(e)}  '
          f'({100 * (np.abs(e) > 12).mean():.0f}%)')
    print(f'  低于示范 >12 mm（压桌风险）: {int((e < -12).sum())}   高于示范 >12 mm（夹空风险）: '
          f'{int((e > 12).sum())}')


if __name__ == '__main__':
    main()
