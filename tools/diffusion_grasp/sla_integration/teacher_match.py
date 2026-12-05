#!/usr/bin/env python3
"""Which checkpoint produced the teacher labels?

The label npz only records `{"teacher": "served"}`; the serve was switched
several times that day, so the version is unknown.  The teacher's own actions
are stored in the npz, so we can just score every candidate checkpoint against
them: the true teacher must be far closer than the others.

    python3 teacher_match.py --episodes 5
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib

import numpy as np

from eval_ours import obs_of, ORDER


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--labels', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/labels'))
    ap.add_argument('--data', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/data/episodes'))
    ap.add_argument('--ckpt-root', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/ckpt/train_ours'))
    ap.add_argument('--candidates', default='ours20a/29999,ours20b/29999,ours21/33999,'
                                            'ours22/33999,ours23/33999,ours24/33999')
    ap.add_argument('--episodes', type=int, default=5)
    args = ap.parse_args()

    from openpi.policies import policy_config
    from openpi.training import config as _config
    cfg = _config.get_config('train_ours')

    ids = [p.stem for p in sorted(args.labels.glob('*.npz'))][::40][: args.episodes]
    print(f'比对集: {ids}', flush=True)
    ref = {}
    for eid in ids:
        z = np.load(args.labels / f'{eid}.npz')
        ref[eid] = (z['action'], z['frames'])

    out = []
    for cand in args.candidates.split(','):
        try:
            policy = policy_config.create_trained_policy(
                cfg, str(args.ckpt_root / cand), repack_transforms=cfg.data.repack_transforms)
        except Exception as exc:            # noqa: BLE001
            print(f'{cand}: 加载失败 {type(exc).__name__}: {exc}', flush=True)
            continue
        errs, grips = [], []
        for eid in ids:
            ep = args.data / eid
            steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
            act, frames = ref[eid]
            for j in range(min(len(steps), len(act))):
                got = np.asarray(policy.infer(obs_of(ep, steps[j]))['actions'][0]) * 1000.0
                errs.append(np.abs(got - act[j, 0] * 1000.0))
                grips.append(abs(float(got[5]) - float(act[j, 0, 5] * 1000.0)))
        e = np.array(errs)
        print(f'{cand:18s} 逐维 MAE ' + ' '.join(f'{v:6.1f}' for v in e.mean(0))
              + f'   夹爪 {np.mean(grips):6.1f}   总计 {e.mean():6.1f}', flush=True)
        out.append((float(e.mean()), cand))
    if out:
        out.sort()
        print(f'\n最可能是 teacher: {out[0][1]}（{out[0][0]:.1f} pulse）')


if __name__ == '__main__':
    main()
