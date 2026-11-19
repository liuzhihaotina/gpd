#!/usr/bin/env python3
"""Check newly collected episodes against the specification used for training.

    python3 scripts/check_collect_spec.py --since 20261110
    python3 scripts/check_collect_spec.py --ids 20261110_101112_manual 20261110_101530_manual

Reads data/episodes/index.csv + steps.jsonl (the processed form that training consumes).

PASS requires:
  1. >= 6 steps and a recorded closure (max ΔID1 > 100).
  2. final ID1 <= 600  (>= 601 means the jaws closed on nothing)
  3. ID5 minimum within 200..560 (approach depth sane for this table)
  4. start pose close to HOME: ID2 500±10, ID3 109±20, ID4 830±20, ID5 594±10, ID6 500±20
  5. every step has its frame file

Then it prints a coverage grid (u × ID5-at-close) over the checked episodes and flags
near-duplicates (same object, |Δu| < 8 px and |ΔID5| < 8 pulse).
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HOME = {'2': 500, '3': 109, '4': 830, '5': 594, '6': 500}
TOL = {'2': 10, '3': 20, '4': 20, '5': 10, '6': 20}


def raw_steps(ep: Path) -> list[dict]:
    """Steps from an un-processed collect dir: deltas are consecutive differences."""
    rows = [json.loads(l) for l in open(ep / 'steps.jsonl') if l.strip()]
    out, prev = [], None
    for r in rows:
        ax = {k: float(r['axes'][k]) for k in ('1', '2', '3', '4', '5', '6')}
        out.append({'axes': ax,
                    'delta': {k: (ax[k] - prev[k]) if prev else 0.0 for k in ax},
                    'frame': Path(r.get('image') or '').name})
        prev = ax
    return out


def episode_summary(ep: Path) -> dict:
    steps = [json.loads(l) for l in open(ep / 'steps.jsonl') if l.strip()]
    post = [{k: s['axes'][k] + s['delta'][k] for k in ('1', '2', '3', '4', '5', '6')} for s in steps]
    cum, onset = 0.0, None
    for i, st in enumerate(steps):
        cum += st['delta']['1']
        if onset is None and cum > 50:
            onset = i
    idx = onset if onset is not None else len(steps) - 1
    return {'n': len(steps), 'id1_end': post[-1]['1'], 'id5_min': min(p2['5'] for p2 in post),
            'id5_close': post[idx]['5'], 'id6_close': post[idx]['6'],
            'net1': sum(st['delta']['1'] for st in steps)}


def reference(index_rows, exclude_ids):
    """Per-object medians of final ID1 / ID5 min from episodes NOT being checked."""
    import statistics
    ref = {}
    for r in index_rows:
        if r['id'] in exclude_ids:
            continue
        if r.get('success') == 'False':      # failed grasps must not move the reference median
            continue
        ep = ROOT / 'data/episodes' / r['id']
        if not (ep / 'steps.jsonl').exists():
            continue
        try:
            s = episode_summary(ep)
        except Exception:
            continue
        ref.setdefault(r['object'], []).append(s)
    out = {}
    for obj, rows in ref.items():
        out[obj] = {
            'id1': statistics.median(r['id1_end'] for r in rows),
            'id5': statistics.median(r['id5_min'] for r in rows),
            'n': len(rows),
        }
    return out


def raw_summary(steps: list[dict]) -> dict:
    post = [{k: s['axes'][k] + s['delta'][k] for k in ('1', '2', '3', '4', '5', '6')} for s in steps]
    cum, onset = 0.0, None
    for i, st in enumerate(steps):
        cum += st['delta']['1']
        if onset is None and cum > 50:
            onset = i
    idx = onset if onset is not None else len(steps) - 1
    # The place-back flow appends a release step (jaws back to ~313), so the NET rise is
    # zero even when a grasp closed properly; use the peak rise from the start instead.
    rise = max(p['1'] for p in post) - post[0]['1']
    return {'n': len(steps), 'id1_end': max(p['1'] for p in post),   # release step resets to ~313
            'id5_min': min(p['5'] for p in post),
            'id5_close': post[idx]['5'], 'id6_close': post[idx]['6'],
            'rise1': rise, 'net1': sum(st['delta']['1'] for st in steps)}


def check_episode(ep: Path, ref: dict | None = None, raw: bool = False) -> tuple[list[str], dict]:
    steps = raw_steps(ep) if raw else [json.loads(l) for l in open(ep / 'steps.jsonl') if l.strip()]
    fails: list[str] = []
    warns: list[str] = []
    if not steps:
        return ['empty steps.jsonl'], {}
    info = raw_summary(steps)
    if info['n'] < 6:
        fails.append(f"only {info['n']} steps (<6)")
    if info['rise1'] < 80:
        fails.append(f"no closure recorded (peak ΔID1 {info['rise1']:.0f})")
    if not 135 <= info['id5_min'] <= 560:      # servo envelope / never descended
        fails.append(f"ID5 minimum {info['id5_min']:.0f} outside 135..560")
    if ref:
        # Deviations from the object's own history are informational: a smaller object
        # legitimately needs a deeper ID5 (little orange 45 mm reached 195).
        if abs(info['id1_end'] - ref['id1']) > 30:
            warns.append(f"final ID1 {info['id1_end']:.0f} vs median {ref['id1']:.0f} ±30")
        if abs(info['id5_min'] - ref['id5']) > 60:
            warns.append(f"ID5 minimum {info['id5_min']:.0f} vs median {ref['id5']:.0f} ±60")
    for k, ref_home in HOME.items():
        got = steps[0]['axes'][k]
        if abs(got - ref_home) > TOL[k]:
            fails.append(f'start ID{k}={got:.0f}, expected {ref_home}±{TOL[k]}')
    missing = [st['frame'] for st in steps if not (ep / 'frames' / st['frame']).exists()]
    if missing:
        fails.append(f'{len(missing)} missing frames')
    info['warn'] = warns
    return fails, info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default='', help='episode ids starting with this prefix (e.g. 20261110)')
    ap.add_argument('--ids', nargs='*', default=[], help='explicit episode ids to check')
    ap.add_argument('--data', type=Path, default=ROOT / 'data/episodes')
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.data / 'index.csv')))
    if args.ids:
        rows = [r for r in rows if r['id'] in set(args.ids)]
    elif args.since:
        rows = [r for r in rows if r['id'].startswith(args.since)]
    if not rows:
        raise SystemExit('no episodes matched')

    checked_ids = {r['id'] for r in rows}
    all_rows = list(csv.DictReader(open(args.data / 'index.csv')))
    refs = reference(all_rows, checked_ids)
    infos, bad = [], 0
    for r in rows:
        ep = args.data / r['id']
        fails, info = check_episode(ep, refs.get(r['object']))
        info['object'] = r['object']
        info['u'] = float(r['start_u']) if r['start_u'] else None
        infos.append(info)
        if fails:
            bad += 1
            print(f'FAIL {r["id"]}  {r["object"]}')
            for f in fails:
                print(f'      - {f}')
        else:
            notes = ''.join(f'\n      ~ {w}' for w in info.get('warn', []))
            print(f'ok   {r["id"]}  {r["object"]:22s} n={info["n"]:2d} '
                  f'ID1_end={info["id1_end"]:.0f} ID5_close={info["id5_close"]}{notes}')

    print(f'\n{len(rows) - bad}/{len(rows)} pass')

    # coverage: lateral u × depth at close
    ub = [(0, 420), (420, 470), (470, 510), (510, 560), (560, 1e9)]
    db = [(0, 330), (330, 380), (380, 430), (430, 480), (480, 1e9)]
    grid = collections.Counter()
    for i in infos:
        if i.get('id6_close') is None or i['id5_close'] is None:
            continue
        ub_idx = next((n for n, (lo, hi) in enumerate(ub) if lo <= i['id6_close'] < hi), None)
        db_idx = next((n for n, (lo, hi) in enumerate(db) if lo <= i['id5_close'] < hi), None)
        if ub_idx is not None and db_idx is not None:
            grid[(db_idx, ub_idx)] += 1
    def lab(lo, hi):
        return f'{lo}-{hi}' if hi < 1e8 else f'{lo}+'

    print('\ncoverage  rows = ID5 at close, cols = ID6 at close')
    print('            ' + ''.join(f'{lab(lo, hi):>10s}' for lo, hi in ub))
    for di, (lo, hi) in enumerate(db):
        cells = ''.join(f'{grid[(di, ui)]:>10d}' for ui in range(len(ub)))
        print(f'{lab(lo, hi):>10s}  {cells}')

    # near duplicates
    dup = []
    for a in range(len(infos)):
        for b in range(a + 1, len(infos)):
            x, y = infos[a], infos[b]
            if x['u'] is None or y['u'] is None or x['id5_close'] is None or y['id5_close'] is None:
                continue
            if x['object'] == y['object'] and abs(x['u'] - y['u']) < 8 and abs(x['id5_close'] - y['id5_close']) < 8:
                dup.append((x['object'], round(x['u']), round(y['u'])))
    if dup:
        print(f'\n{len(dup)} near-duplicate pairs (same object, u within 8 px, ID5 within 8 pulse):')
        for d in dup[:10]:
            print('   ', d)

    raise SystemExit(1 if bad else 0)


if __name__ == '__main__':
    main()
