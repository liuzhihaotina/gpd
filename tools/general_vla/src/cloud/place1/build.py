"""Freeze place1 as four disjoint LeRobot v2.1 datasets. Never rebuild the source tree."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pyarrow.parquet as pq

GV = Path(__file__).resolve().parents[3]
DG = GV.parent / 'diffusion_grasp'
sys.path.insert(0, str(DG / 'scripts'))
import to_lerobot as export

VAL = {'20261215_220130_manual', '20261217_181325_manual', '20261217_212922_manual',
       '20261217_215108_manual', '20261218_132101_manual'}
PLACE = 'put the red block on the left side of the green block'
GRASP = 'grasp the object on the table'
# Sorted IDs, one per line including the final newline, from the approved 6df7a0e snapshot.
IDS_HASH = {
    'place': '4a9c8030c0097f6228eb7460653dde6b6f26425b223481cc5ee07ce52281e7ba',
    'val': 'fa5cd5f7fc86f92cd6a56cdfc8e42f52cb24695cb8b20bf787f2658613fbfa6e',
    'grasp': 'f6b50c90fe78bad3dc819e552baea8e912ad2b9360828b7f281d9424e2d70cd8',
}
EXPECTED = {'place': (30, 867), 'val': (5, 134), 'grasp': (220, 3892), 'edge': (60, 980)}
H = 50


def check(condition, message):
    if not condition:
        raise ValueError(message)


def read_steps(ep):
    return [json.loads(line) for line in (ep / 'steps.jsonl').read_text().splitlines() if line]


def three_views(ep, steps):
    frames = ep / 'frames'
    return all(s.get('frame_ext') and (frames / s['frame_ext']).is_file()
               and (frames / s['frame']).is_file()
               and (frames / (Path(s['frame']).stem + '_depth_rgb.png')).is_file() for s in steps)


def select(episodes):
    rows = list(csv.DictReader((episodes / 'index.csv').open()))
    index = {r['id']: r for r in rows if r['success'] == 'True'}
    check(len(index) == len(rows) == 892, 'unexpected episode snapshot')
    data = GV / 'data'
    tasks = set((data / 'task_ok_ids.txt').read_text().split())
    report = list(csv.DictReader((data / 'task_annotation_report.csv').open()))
    check(tasks == {r['id'] for r in report if r['ok'] == r['label_ok'] == 'True'}
          == set(json.loads((data / 'task_map.json').read_text())), 'task gate mismatch')
    edge = {r['eid'] for r in json.loads((GV / 'docs/results/eval_lang1_9999_result.json').read_text())['rows']}
    pool = {i for i in index if i not in tasks and three_views(episodes / i, read_steps(episodes / i))}
    check(VAL <= tasks <= index.keys() and edge <= pool and len(pool) == 280, 'holdout mismatch')
    groups = {'place': tasks - VAL, 'val': VAL, 'grasp': pool - edge, 'edge': edge}
    for name, ids in groups.items():
        digest = hashlib.sha256(''.join(f'{i}\n' for i in sorted(ids)).encode()).hexdigest()
        check(name == 'edge' or digest == IDS_HASH[name], f'{name} ID hash mismatch')
        check((len(ids), sum(int(index[i]['n_transitions']) for i in ids)) == EXPECTED[name], name)
    return {k: [index[i] for i in sorted(ids)] for k, ids in groups.items()}


def windows(state, action):
    """Deltas relative to window start, absolute ID1. No cross-episode or padded values."""
    for t, q in enumerate(state):
        chunk = action[t:t+H].copy()
        chunk[:, :5] -= q[:5]
        yield chunk


def stats(values, weights):
    x = np.concatenate(values).astype(np.float64)
    w = np.concatenate(weights).astype(np.float64)
    w /= w.sum()
    mu = w @ x
    quantiles = []
    for col in x.T:
        order = np.argsort(col)
        quantiles.append(col[order][np.searchsorted(w[order].cumsum(), [.01, .99])])
    lo, hi = np.array(quantiles).T
    check(np.isfinite(x).all() and (hi > lo).all(), 'invalid normalization')
    return dict(mean=mu.tolist(), std=np.sqrt(w @ (x-mu)**2).tolist(), q01=lo.tolist(), q99=hi.tolist())


def build(out):
    episodes = DG / 'data/episodes'
    groups = select(episodes)
    out.mkdir(parents=True, exist_ok=False)
    export.STATE_DIM = 6
    args = argparse.Namespace(data=episodes, no_depth_slot=False, fps=30)
    states, actions, sw, aw = [], [], [], []
    manifest = {'horizon': H, 'order': list(export.ORDER), 'sources': {}}
    for name, rows in groups.items():
        root = out / name
        place = name in ('place', 'val')
        prompt = PLACE if place else GRASP
        meta = root / 'meta'
        root.mkdir()
        export.write_split(args, root, rows, name, prompt)
        records = [json.loads(x) for x in (meta / 'episodes.jsonl').read_text().splitlines()]
        check(len(rows) == len(records), name)
        valid = 0
        for i, (r, record) in enumerate(zip(rows, records)):
            eid = r['id']
            ep = episodes / eid
            steps = read_steps(ep)
            check(three_views(ep, steps) and record['length'] == len(steps), eid)
            check(i == record['episode_index'] and record['tasks'] == [prompt], eid)
            record.update(episode_id=eid, object_name=r['object'])
            tb = pq.read_table(root / f'data/chunk-000/episode_{i:06d}.parquet')
            q = np.asarray(tb['observation.state'].to_pylist(), dtype=np.float32)
            a = np.asarray(tb['action'].to_pylist(), dtype=np.float32)
            check(set(tb['task_index'].to_pylist()) == {0} and set(tb['episode_index'].to_pylist()) == {i}, eid)
            np.testing.assert_array_equal(np.rint(q*1000), [[s['axes'][k] for k in export.ORDER] for s in steps])
            np.testing.assert_array_equal(np.rint(a*1000), [[s['axes'][k]+s['delta'][k] for k in export.ORDER] for s in steps])
            np.testing.assert_array_equal(a[:-1], q[1:])
            if place:
                ann = json.loads((GV / 'data/annotations' / f'{eid}.json').read_text())
                ph = ann['phases']
                check(ann['task'] == 'place_side' and r['object'] == 'red_block_30mm' and
                      ann['target_object'] == 'green_block_30mm' and ann['relation'] in (None, 'left') and
                      ann['label_check']['ok'] and prompt in ann['instruction'], eid)
                t = ph['release'] - 1
                check(0 <= ph['close'] < ph['lift'] <= t < len(a) and a[t, 5] < q[t, 5], eid)
                record.update(relation='left', target_object=ann['target_object'], phases=ph,
                              b_xy_mm=ann['b_xy_mm'], target_xy_mm=ann['target_xy_mm'])
            valid += sum(min(H, len(q)-t) for t in range(len(q)))
            if name in ('place', 'grasp'):
                # Match task probabilities and the per-window mean in the masked training loss.
                mass = (0.7 if place else 0.3) / EXPECTED[name][1]
                states.append(q)
                sw.append(np.full(len(q), mass))
                for chunk in windows(q, a):
                    actions.append(chunk)
                    aw.append(np.full(len(chunk), mass/len(chunk)))
        (meta / 'episodes.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in records))
        manifest['sources'][name] = dict(episodes=len(rows), frames=sum(x['length'] for x in records),
                                         prompt=prompt, valid_slots=valid, ids=[r['id'] for r in rows])
        print('VERIFIED', name, len(rows), 'valid slots', valid, flush=True)
    norm = {'state': stats(states, sw), 'actions': stats(actions, aw)}
    assets = out / 'assets/place1'
    assets.mkdir(parents=True)
    (assets / 'norm_stats.json').write_text(json.dumps({'norm_stats': norm}, indent=2)+'\n')
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    with (out / 'SHA256SUMS').open('x') as f:
        for p in sorted(out.rglob('*')):
            if p.is_file() and p.name != 'SHA256SUMS':
                print(hashlib.sha256(p.read_bytes()).hexdigest(), ' ', p.relative_to(out), sep='', file=f)
    print('READY', out)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    build(parser.parse_args().out)
