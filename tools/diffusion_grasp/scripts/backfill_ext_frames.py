#!/usr/bin/env python3
"""Fill missing external-camera frames by copying the previous step's frame.

    python3 scripts/backfill_ext_frames.py                 # dry run, just report
    python3 scripts/backfill_ext_frames.py --apply         # do it
    python3 scripts/backfill_ext_frames.py --apply --since 20261114

Why this is safe: the D435i is static, so the external view of two consecutive steps differs
only by the arm's motion within ~1 s. A single missing frame used to make to_lerobot fall back
to the wrist view for the WHOLE episode; a copied neighbour keeps cam_high meaningful.

Each filled row gets "image_ext_reused": true, and the checker reports those separately.
The original steps.jsonl is backed up once as steps.jsonl.bak-ext.
"""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def episodes(since: str, buckets: tuple[str, ...]):
    for steps in sorted(ROOT.glob('data/collect/*/*/*/steps.jsonl')):
        day = steps.parent.parent.parent.name          # data/collect/<day>/<bucket>/<ep>/steps
        if since and not day.startswith(since):
            continue
        if steps.parent.parent.name not in buckets:
            continue
        yield steps


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--since', default='')
    ap.add_argument('--buckets', nargs='*', default=['episodes'])
    ap.add_argument('--apply', action='store_true')
    args = ap.parse_args()

    total_fill, total_ep = 0, 0
    for steps in episodes(args.since, tuple(args.buckets)):
        ep = steps.parent
        rows = [json.loads(l) for l in steps.read_text().splitlines() if l.strip()]
        last_ext = None
        changed = 0
        for r in rows:
            if r.get('kind') != 'snapshot':
                continue
            ext = r.get('image_ext')
            if ext and (ep / ext).exists():
                last_ext = ep / ext
                continue
            if last_ext is None:
                continue                      # nothing earlier to copy
            idx = Path(r['image']).stem          # '007'
            dst = ep / 'frames' / f'{idx}_ext.jpg'
            print(f'{"fill " if args.apply else "would"} {ep.name}/{dst.name}  ← {last_ext.name}')
            if args.apply:
                if not (ep / 'steps.jsonl.bak-ext').exists():
                    shutil.copy2(steps, ep / 'steps.jsonl.bak-ext')
                shutil.copy2(last_ext, dst)
                r['image_ext'] = f'frames/{dst.name}'
                r['image_ext_reused'] = True
            last_ext = dst
            changed += 1
        if changed and args.apply:
            steps.write_text('\n'.join(json.dumps(r, ensure_ascii=False) for r in rows) + '\n')
            total_fill += changed
            total_ep += 1
        elif changed:
            total_fill += changed
            total_ep += 1
    print(f'\n{"已补" if args.apply else "将补"} {total_fill} 帧，涉及 {total_ep} 集')


if __name__ == '__main__':
    main()
