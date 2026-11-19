#!/usr/bin/env python3
"""Record u/v for manual episodes that were collected without --prompt.

Those episodes have u=null in detections.jsonl, so the coverage grid cannot see them.
This runs the detector once on each episode's HOME frame and appends the result to that
episode's own detections.jsonl (so the episode stays self-describing and is counted once).

    python3 scripts/backfill_placements.py --object little_orange_45mm --prompt "an orange"
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

import collect_expert as CE                               # noqa: E402
from detect_client import make_detector                   # noqa: E402
from PIL import Image                                     # noqa: E402


def has_uv(det: Path) -> bool:
    if not det.exists():
        return False
    for line in det.open():
        try:
            r = json.loads(line).get('features') or {}
        except json.JSONDecodeError:
            continue
        if r.get('u') is not None and r.get('v') is not None:
            return True
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object', required=True)
    ap.add_argument('--prompt', required=True)
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--limit', type=int)
    args = ap.parse_args()

    todo = []
    for ep in sorted(CE.COLLECT.glob('*/*/*')):
        meta = ep / 'meta.json'
        if not meta.exists() or json.loads(meta.read_text()).get('object') != args.object:
            continue
        if not has_uv(ep / 'detections.jsonl') and (ep / 'frames' / '000.jpg').exists():
            todo.append(ep)
    if args.limit:
        todo = todo[:args.limit]
    print(f'{len(todo)} episodes need u/v')
    if not todo:
        return

    with make_detector(args.detector) as det:
        for ep in todo:
            r = det.detect(Image.open(ep / 'frames' / '000.jpg'), args.prompt)
            if r.get('u') is None:
                print(f'  {ep.name}: detector found nothing')
                continue
            rec = {'i': -1, 'frame': '000.jpg', 'backfilled': True,
                   'features': {**r, 'status': 'BACKFILL'}, 'serv': None}
            with (ep / 'detections.jsonl').open('a') as fh:
                fh.write(json.dumps(rec) + '\n')
            print(f'  {ep.name}: u={r["u"]:.0f} v={r["v"]:.0f} score={r.get("score", 0):.2f}')


if __name__ == '__main__':
    main()
