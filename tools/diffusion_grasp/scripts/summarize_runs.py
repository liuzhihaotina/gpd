#!/usr/bin/env python3
"""Summary table of real runs: success, clamp ID1, lift delta, servo error.

    python3 scripts/summarize_runs.py --since 20261113
    python3 scripts/summarize_runs.py --last 10
"""
from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default='', help='run id prefix, e.g. 20261113')
    ap.add_argument('--last', type=int, default=0)
    args = ap.parse_args()

    files = sorted(glob.glob(str(ROOT / 'data/real_runs/*/result.json')))
    rows = []
    for f in files:
        name = Path(f).parent.name
        if args.since and args.since not in name:
            continue
        try:
            r = json.loads(Path(f).read_text())
        except (OSError, ValueError):
            continue
        s = r.get('servo') or {}
        rows.append((name, bool(r.get('success')), r.get('id1_after_close'),
                     r.get('id1_grew_after_lift'), s.get('err'), r.get('outcome'),
                     (r.get('object') or '?')[:18]))
    if args.last:
        rows = rows[-args.last:]
    if not rows:
        raise SystemExit('no runs matched')

    print(f'{"run":22s} {"object":18s} {"ok":4s} {"ID1":>4s} {"lift":>5s} {"servo err":>12s}  outcome')
    for n, ok, i1, g, err, out, obj in rows:
        print(f'{n:22s} {obj:18s} {"OK" if ok else "FAIL":4s} {str(i1):>4s} {str(g):>5s} '
              f'{str(err):>12s}  {out}')
    good = sum(1 for r in rows if r[1])
    print(f'\n{good}/{len(rows)} success ({good / len(rows):.0%})')


if __name__ == '__main__':
    main()
