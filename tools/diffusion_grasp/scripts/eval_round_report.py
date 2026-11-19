#!/usr/bin/env python3
"""Summarise validation runs into one fixed table, so rounds are comparable.

    python3 scripts/eval_round_report.py                    # every run with a result.json
    python3 scripts/eval_round_report.py --since 20261119    # one day
    python3 scripts/eval_round_report.py --object red_block_30mm --last 10
    python3 scripts/eval_round_report.py --write            # save data/validation/summary_<ts>.md

Metrics per episode, all from the run directory (no extra bookkeeping):

* outcome / success
* close ID1 - how wide the jaws stopped (a bare 30 mm block is 500-520)
* close tip z (FK) - below ~15 mm means the fingers are on the table
* steps, empty-grasp retries, planned-close activations, connection drops
* tool-point difference at close, when the run printed it
"""
from __future__ import annotations

import argparse
import glob
import json
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import arm_kinematics as K                               # noqa: E402

TP = re.compile(r'示范工具点 x (-?\d+) z (-?\d+) mm ｜ 当前 x (-?\d+) z (-?\d+) mm ｜ '
                r'差 ([+-]\d+) / ([+-]\d+)')
ARRIVE = re.compile(r'到位检查：差 (\d+) pulse，指尖 z (-?\d+) mm')


def load(run: Path):
    rj = run / 'result.json'
    if not rj.exists():
        return None
    r = json.loads(rj.read_text())
    log = (run / 'console.log').read_text(errors='replace') if (run / 'console.log').exists() else ''
    steps = []
    if (run / 'steps.jsonl').exists():
        steps = [json.loads(l) for l in (run / 'steps.jsonl').open() if l.strip()]
    z_close = None
    m = ARRIVE.findall(log)
    if m:
        z_close = float(m[-1][1])
    elif steps and steps[-1].get('axes_before'):
        z_close = K.fk({k: float(v) for k, v in steps[-1]['axes_before'].items()})[2] * 1000.0
    tp = TP.findall(log)
    return {
        'run': run.name,
        'object': r.get('object'),
        'model': r.get('served_model') or r.get('model') or '?',
        'success': bool(r.get('success')),
        'outcome': r.get('outcome'),
        'id1': r.get('id1_after_close'),
        'z_close': z_close,
        'steps': len(steps),
        'empty_retries': log.count('空夹（ID1 到'),
        'planned_close': log.count('计划的闭爪位形'),
        'conn_drops': log.count('推理连接中断'),
        'dx': int(tp[-1][4]) if tp else None,
        'dz': int(tp[-1][5]) if tp else None,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default=None, help='date prefix, e.g. 20261119')
    ap.add_argument('--object')
    ap.add_argument('--last', type=int, default=0, help='only the newest N runs per object')
    ap.add_argument('--write', action='store_true')
    args = ap.parse_args()

    runs = sorted(ROOT.glob('data/real_runs/v2_*'))
    if args.since:
        runs = [r for r in runs if r.name >= 'v2_' + args.since]
    rows = [x for x in (load(r) for r in runs) if x and x['outcome'] != 'dry_run']
    if args.object:
        rows = [x for x in rows if x['object'] == args.object]
    if args.last:
        keep = {}
        for x in reversed(rows):
            keep[x['object']] = keep.get(x['object'], 0) + 1
        rows = [x for x in rows if keep.get(x['object'], 0) <= args.last or True]
        rows = rows[-args.last * max(1, len({x['object'] for x in rows})):]

    if not rows:
        print('没有可用的 run')
        return

    lines = ['| run | 物体 | 模型 | 结果 | ID1 | 闭爪 z | 步数 | 空夹重试 | x/z 差 |',
             '|---|---|---|---|---|---|---|---|---|']
    for x in rows:
        lines.append(f"| {x['run'][-6:]} | {str(x['object'])[:18]} | {x['model'].split('/')[-2] if '/' in x['model'] else x['model']} | "
                     f"{'OK' if x['success'] else 'FAIL'} | {x['id1']} | "
                     f"{'' if x['z_close'] is None else round(x['z_close'])} | {x['steps']} | "
                     f"{x['empty_retries']} | {x['dx']}/{x['dz']} |")

    by_obj = {}
    for x in rows:
        by_obj.setdefault(x['object'], []).append(x)
    lines += ['', '| 物体 | 成功 | 闭爪 z 中位 | z<15 mm | 平均步数 |', '|---|---|---|---|---|']
    for obj, xs in sorted(by_obj.items()):
        ok = sum(1 for x in xs if x['success'])
        zs = sorted(x['z_close'] for x in xs if x['z_close'] is not None)
        med = zs[len(zs) // 2] if zs else None
        low = sum(1 for z in zs if z < 15)
        steps = sum(x['steps'] for x in xs) / len(xs)
        lines.append(f'| {str(obj)[:20]} | {ok}/{len(xs)} | '
                     f'{"" if med is None else round(med)} | {low} | {steps:.1f} |')

    text = '\n'.join(lines)
    print(text)
    if args.write:
        out = ROOT / 'data/validation'
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"summary_{time.strftime('%Y%m%d_%H%M%S')}.md"
        p.write_text(text + '\n')
        print(f'\n→ {p.relative_to(ROOT)}')


if __name__ == '__main__':
    main()
