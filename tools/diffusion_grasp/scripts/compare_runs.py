#!/usr/bin/env python3
"""Summarise real_runs: success rate and grasp numbers per policy.

    python3 scripts/compare_runs.py            # all runs
    python3 scripts/compare_runs.py --since 20261109
"""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def run_row(d: Path) -> dict | None:
    rj = d / 'result.json'
    if not rj.exists():
        return None
    r = json.loads(rj.read_text())
    close_id5, steps, first_close = None, 0, None
    log = d / 'steps.jsonl'
    if log.exists():
        rows = [json.loads(l) for l in log.open() if l.strip()]
        steps = len(rows)
        for i, row in enumerate(rows):
            c = row.get('close')
            if c:
                close_id5 = c.get('id5')
                first_close = i
                break
    return {
        'run': d.name,
        'policy': r.get('policy') or ('remote' if str(r.get('model')) in ('None', '') else 'local'),
        'model': Path(r.get('model') or '').stem,
        'success': r.get('success'),
        'id1_close': r.get('id1_after_close'),
        'id1_lift': r.get('id1_after_lift'),
        'grew': r.get('id1_grew_after_lift'),
        'id5_close': close_id5,
        'close_step': first_close,
        'steps': steps,
        'outcome': r.get('outcome'),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default='', help='only runs whose id starts with this (e.g. 20261109)')
    args = ap.parse_args()

    rows = [r for d in sorted((ROOT / 'data/real_runs').iterdir())
            if d.is_dir() and (r := run_row(d)) and r['run'].startswith(f'v2_{args.since}')]
    rows = [r for r in rows if r['run'] >= f'v2_{args.since}'] if args.since else rows
    print(f"{'run':26s} {'policy':7s} {'ok':4s} {'ID1':>5s} {'Δlift':>6s} {'ID5c':>5s} {'step':>4s} {'out':>9s}")
    for r in rows:
        print(f"{r['run']:26s} {r['policy']:7s} {str(r['success']):4s} "
              f"{str(r['id1_close']):>5s} {str(r['grew']):>6s} {str(r['id5_close']):>5s} "
              f"{str(r['close_step']):>4s} {str(r['outcome']):>9s}")

    agg = defaultdict(lambda: [0, 0])
    for r in rows:
        if r['success'] is not None:
            agg[r['policy']][1] += 1
            agg[r['policy']][0] += 1 if r['success'] else 0
    print()
    for k, (ok, n) in agg.items():
        print(f'{k:8s}  {ok}/{n}  {100 * ok / n:.0f}%')


if __name__ == '__main__':
    main()
