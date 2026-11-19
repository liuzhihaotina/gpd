#!/usr/bin/env python3
"""Per-object close-pose table (u, v -> demonstrated ID3/ID4/ID5/ID6) for run_v2 --hint.

    python3 scripts/build_close_hints.py

Why a table and not a median: at a fixed u the correct ID5 varies 213..357 with v
(r=0.94 for the green block). A single per-object median is 2-3 cm wrong; the nearest few
episodes in (u, v) are accurate to ~1 cm, which is what the operator needs to type a target.
"""
from __future__ import annotations

import csv
import glob
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def placements(obj: str) -> dict[str, tuple[float, float]]:
    """Both collect dirs and the flattened training set: 87 of the red-block episodes only
    exist under data/episodes (they came from the older pure_vision_grasp dataset)."""
    out: dict[str, tuple[float, float]] = {}
    dets = glob.glob(str(ROOT / 'data/collect/*/*/*/detections.jsonl')) + \
        glob.glob(str(ROOT / 'data/episodes/*/detections.jsonl'))
    for det in dets:
        meta = Path(det).with_name('meta.json')
        if not meta.exists():
            continue
        m = json.loads(meta.read_text())
        if (m.get('object') or (m.get('index') or {}).get('object')) != obj:
            continue
        for line in open(det):
            f = json.loads(line).get('features') or {}
            if f.get('u') is not None:
                m = re.search(r'(\d{8}_\d{6})', Path(det).parent.name)
                out[m.group(1) if m else Path(det).parent.name] = (float(f['u']), float(f['v']))
                break
    return out


def main():
    rows = list(csv.DictReader(open(ROOT / 'data/episodes/index.csv')))
    objs = sorted({r['object'] for r in rows})
    table: dict[str, list[list[float]]] = {}
    for obj in objs:
        place = placements(obj)
        for r in rows:
            if r['object'] != obj:
                continue
            m = re.search(r'(\d{8}_\d{6})', r['id'])
            key = m.group(1) if m else r['id']
            if key not in place:
                continue
            steps = [json.loads(l) for l in open(ROOT / 'data/episodes' / r['id'] / 'steps.jsonl') if l.strip()]
            post = [{k: s['axes'][k] + s['delta'][k] for k in '123456'} for s in steps]
            i = next((j for j, p in enumerate(post) if p['1'] - post[0]['1'] > 50), None)
            if i is None:
                continue
            u, v = place[key]
            table.setdefault(obj, []).append(
                [round(u), round(v), post[i]['3'], post[i]['4'], post[i]['5'], post[i]['6']])
    (ROOT / 'data/close_hints.json').write_text(json.dumps(table, ensure_ascii=False, indent=0))
    for obj in sorted(table):
        print(f'{obj:24s} {len(table[obj]):3d} 条 (u, v, ID3, ID4, ID5, ID6)')


if __name__ == '__main__':
    main()
