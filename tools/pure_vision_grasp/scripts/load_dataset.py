#!/usr/bin/env python3
"""Load a collected grasp dataset as (observation, action, next observation, label).

Reads ``manifest.json`` produced by ``organize_dataset.py`` and turns every
``kind=action`` row into one training transition:

    obs       : features at snapshot i
    action    : per-axis sum of the chunk commands between snapshot i and i+1
    realised  : measured pulse difference between the two snapshots
    next_obs  : features at snapshot i+1
    success   : episode label (True / False / None)

Granularity is one transition per pose (11 snapshots -> 10 transitions), because
the recorder stores a feature snapshot only at pose boundaries.  ``chunks`` keeps
the individual commands so a finer model can still see them.

Observation vector (the shape the policy sees), 11 numbers:
    u/640, y_top/400, w/250, du/640, dv/400, s/250,
    pose3/1000, pose4/1000, pose5/1000, pose6/1000, step/40

Caveat: ``steps.jsonl`` stores a full feature snapshot only at pose boundaries,
so ``next_obs`` for a mid-pose action is the *next snapshot*, not the immediate
next state.  ``obs_source`` records 'snapshot' or 'interpolated' so training can
filter if that matters.

Usage
-----
    python3 scripts/load_dataset.py <dataset_dir> [--bucket episodes] [--stats]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

FEATURE_KEYS = ('u', 'v', 'y_top', 'w', 's', 'du', 'dv')
POSE_KEYS = ('3', '4', '5', '6')


def obs_vector(snapshot, step_index=0):
    def num(key, scale):
        value = snapshot.get(key)
        return 0.0 if value is None else float(value) / scale
    vec = [num('u', 640), num('y_top', 400), num('w', 250),
           num('du', 640), num('dv', 400), num('s', 250)]
    axes = snapshot.get('axes') or {}
    vec += [float(axes.get(k, 0)) / 1000.0 for k in POSE_KEYS]
    vec.append(min(step_index, 40) / 40.0)
    return vec


# ID2 joins the action space on 2026-10-30: when the block sits far to one
# side the wrist has to roll so the jaws close parallel to it, and with ID2
# pinned at 500 that correction was simply impossible to learn.
PREDICT_AXES = ('2', '3', '4', '5', '6')


def action_vector(action, axes=None):
    """Previous action as observation: Δ3..Δ6 (÷100) plus a close flag.

    Without this the policy cannot tell "I asked for -40 and nothing moved" from
    "I have not asked yet", so in a deadband step it repeats the same request and
    then escalates (observed 2026-10-29 22:59: -40 → -50 → -77 → -146).
    """
    action = action or {}
    return [float(action.get(axis, 0)) / 100.0 for axis in (axes or PREDICT_AXES)] + \
           [1.0 if '1' in action else 0.0]


def load_episode(episode_dir):
    rows = [json.loads(line) for line in
            (Path(episode_dir) / 'steps.jsonl').read_text().splitlines() if line.strip()]
    snapshots = [r for r in rows if r.get('kind') == 'snapshot']
    actions = [r for r in rows if r.get('kind') == 'action']
    label = {}
    if (Path(episode_dir) / 'label.json').exists():
        label = json.loads((Path(episode_dir) / 'label.json').read_text())

    # 观测只在位形边界记录（每个 pose 一张图），所以按「相邻快照之间」聚合成宏动作：
    #   obs      = 快照 i 的特征
    #   action   = 这一段里所有分块命令的逐轴累加（希望走多远）
    #   realised = 快照 i+1 与 i 的位形差（实际走了多远）
    #   next_obs = 快照 i+1 的特征
    # 这正是 (s, a, s')，而且 s' 是实测的，不是推算的。
    # 行是按执行顺序写的：snapshot → 若干 action → snapshot → ...
    # 所以按位置切段，每段就是「前一个快照到下一个快照之间的所有分块命令」。
    segments, current, seen = [], [], 0
    for row in rows:
        if row.get('kind') == 'snapshot':
            if seen > 0:
                segments.append(current)
            current, seen = [], seen + 1
        elif row.get('kind') == 'action':
            current.append(row)
    if seen > 1:
        segments.append(current)

    transitions = []
    for i, segment in enumerate(segments[:len(snapshots) - 1]):
        left, right = snapshots[i], snapshots[i + 1]
        left_axes = left.get('axes') or {}
        right_axes = right.get('axes') or {}
        commanded = {}
        for action in segment:
            for axis, delta in (action.get('action') or {}).items():
                commanded[axis] = commanded.get(axis, 0) + delta
        realised = {k: int(right_axes[k]) - int(left_axes[k])
                    for k in right_axes if k in left_axes and
                    int(right_axes[k]) != int(left_axes[k])}
        prev_action = transitions[-1]['action'] if transitions else {}
        transitions.append({
            'obs': obs_vector(left, i),
            'prev_action': prev_action,
            'action': commanded,
            'realised': realised,
            'next_obs': obs_vector(right, i + 1),
            'chunks': [a.get('action') for a in segment],
            'n_chunks': len(segment),
            'status': 'MIXED' if len(segment) > 1 else
                      (segment[0].get('status') if segment else None),
            'obs_source': 'snapshot',
        })
    return {'dir': str(episode_dir), 'label': label, 'transitions': transitions}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('dataset_dir')
    parser.add_argument('--bucket', default='episodes',
                        choices=['episodes', 'rejected', 'legacy', 'all'])
    parser.add_argument('--stats', action='store_true')
    args = parser.parse_args(argv)

    root = Path(args.dataset_dir)
    manifest_path = root / 'manifest.json'
    if not manifest_path.exists():
        print('manifest.json 不存在，先跑 organize_dataset.py', file=sys.stderr)
        return 2
    manifest = json.loads(manifest_path.read_text())
    entries = [e for e in manifest['episodes']
               if args.bucket == 'all' or e['bucket'] == args.bucket]

    episodes = [load_episode(root / entry['path']) for entry in entries]
    total = sum(len(ep['transitions']) for ep in episodes)
    if args.stats:
        print(f'集数={len(episodes)} 转移={total} '
              f'成功={sum(1 for ep in episodes if ep["label"].get("success") is True)} '
              f'失败={sum(1 for ep in episodes if ep["label"].get("success") is False)}')
        dims = len(episodes[0]['transitions'][0]['obs']) if total else 0
        print(f'观测维度={dims}（u, y_top, w, du, dv, s, pose3..6, step）')
        if total:
            keys = {}
            for ep in episodes:
                for t in ep['transitions']:
                    for k in (t['action'] or {}):
                        keys[k] = keys.get(k, 0) + 1
            print('动作里出现的轴:', dict(sorted(keys.items())))
    else:
        print(json.dumps([{'dir': ep['dir'], 'success': ep['label'].get('success'),
                           'transitions': len(ep['transitions'])} for ep in episodes],
                         ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
