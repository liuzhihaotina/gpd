#!/usr/bin/env python3
"""Turn a real_run directory into the eval_episodes format so the offline evaluator can score it.

    python3 scripts/real_run_to_eval.py --runs v2_20261123_050512 v2_20261123_132104 \
        --out data/eval_newobj --object any_new_object

eval_ours.py reads:  steps.jsonl {axes, delta, frame, image_ext?} + meta.json {object} + frames/.
A real run stores steps.jsonl {axes_before, move, frame, ...} and result.json, so this convert
is mostly renaming plus deriving delta from consecutive poses (the last step uses `move`).

New-object runs were recorded without --save-ext, so cam_high has no frame: eval_ours then
feeds the black slot, which is exactly what the model was trained to tolerate.
"""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ORDER = ('2', '3', '4', '5', '6', '1')


def convert(run: Path, out: Path, object_name: str) -> dict | None:
    sp = run / 'steps.jsonl'
    if not sp.exists():
        print(f'  跳过 {run.name}: 没有 steps.jsonl')
        return None
    steps = [json.loads(l) for l in sp.open() if l.strip()]
    steps = [s for s in steps if s.get('axes_before')]
    if len(steps) < 3:
        print(f'  跳过 {run.name}: 只有 {len(steps)} 步')
        return None

    out_ep = out / run.name
    (out_ep / 'frames').mkdir(parents=True, exist_ok=True)
    for src in (run / 'frames').glob('*'):
        if src.is_file():
            shutil.copy2(src, out_ep / 'frames' / src.name)

    rows = []
    for i, s in enumerate(steps):
        ax = {k: float(s['axes_before'][k]) for k in s['axes_before']}
        if i + 1 < len(steps):
            nxt = {k: float(steps[i + 1]['axes_before'][k]) for k in steps[i + 1]['axes_before']}
            delta = {k: nxt[k] - ax[k] for k in ORDER}
        else:
            mv = s.get('move') or {}
            delta = {k: float(mv.get(k, 0.0)) for k in ORDER}
        frame = s.get('frame')
        ext = s.get('image_ext') or s.get('frame_ext')
        row = {'kind': 'eval', 'tag': f'{run.name}_{i:02d}',
               'axes': {k: int(round(ax[k])) for k in ORDER},
               'delta': {k: int(round(delta[k])) for k in ORDER},
               'frame': frame}
        if ext and (out_ep / 'frames' / ext).exists():
            row['image_ext'] = ext
        rows.append(row)

    (out_ep / 'steps.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\n')
    (out_ep / 'meta.json').write_text(json.dumps({
        'schema': 'episode_v2', 'kind': 'eval', 'object': object_name,
        'started': run.name, 'promoted_from': str(run)}, ensure_ascii=False))
    res = {}
    try:
        res = json.loads((run / 'result.json').read_text())
    except Exception:
        pass
    (out_ep / 'label.json').write_text(json.dumps({
        'success': bool(res.get('success')),
        'label_source': 'operator',
        'id1_closed': res.get('id1_after_close'),
        'promoted_from': str(run),
        'note': 'new-object validation run, never used for training'}, ensure_ascii=False))
    return {'id': run.name, 'object': object_name, 'n': len(rows),
            'success': res.get('success'), 'id1': res.get('id1_after_close')}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='+', required=True, help='real_runs 目录名')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--object', default='any_new_object')
    args = ap.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    for name in args.runs:
        run = ROOT / 'data' / 'real_runs' / name
        if not run.exists():
            print(f'  没有 {run}')
            continue
        info = convert(run, args.out, args.object)
        if info:
            rows.append(info)
            print(f'  {info["id"]}: {info["n"]} 步, success={info["success"]}, ID1={info["id1"]}')

    idx = args.out / 'index.csv'
    header = 'id,source,object,success,n_transitions,id1_closed\n'
    idx.write_text(header + ''.join(
        f'{r["id"]},real_run,{r["object"]},{r["success"]},{r["n"]},{r["id1"]}\n' for r in rows))
    print(f'写好 {len(rows)} 集 → {args.out}（index.csv 已更新）')


if __name__ == '__main__':
    main()
