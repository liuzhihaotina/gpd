#!/usr/bin/env python3
"""Print the placement coverage for an object, without touching the arm.

    python3 scripts/coverage_report.py --object green_block_30mm

Two views, because they answer different questions:

* the 3x3 calibrated grid - which area of the table has episodes
* the v bands - v is what decides the close height (ID5 vs v: r = 0.94 on the green block),
  so a well-covered grid can still hide a missing depth range

Called from collect_ext.sh before each episode, so the coverage is visible while collecting.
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
import collect_one as CO                                  # noqa: E402


def _grid(obj):
    law = json.loads(CE.E.LAW.read_text())
    grid = {(c[0], c[1]): c[2:] for c in CE.cells(law)}
    counts = CO.cell_counts(obj, law)
    return grid, counts


def render_grid(obj, target, kind, total=None):
    """3x3 map of the calibrated table: rows are v (far -> near), columns are u (left -> right)."""
    law = json.loads(CE.E.LAW.read_text())
    grid = {(c[0], c[1]): c[2:] for c in CE.cells(law)}
    counts = CO.cell_counts(obj, law, kind)
    total = len(CO.episode_placements(obj, kind)) if total is None else total
    head = f'{obj}  {total} 集   单元格 = 已有/目标'
    lines = [head, ' ' * 11 + ''.join(f'{"u" + format(grid[(i, 0)][0], ".0f") + "-" + format(grid[(i, 0)][1], ".0f"):>13}'
                                      for i in range(3))]
    for j in range(3):
        row = f'{"v" + format(grid[(0, j)][2], ".0f") + "-" + format(grid[(0, j)][3], ".0f"):>10}  '
        for i in range(3):
            c = counts[(i, j)]
            mark = 'OK ' if c >= target else f'差{target - c}'
            row += f'{f"{c}/{target} {mark}":>13}'
        lines.append(row)
    return '\n'.join(lines)


def placement_note(obj, u, v, target=4, kind=None):
    """One line: which cell of the 3x3 map this placement is, and how full it is."""
    law = json.loads(CE.E.LAW.read_text())
    c = CE.cell_of(law, u, v)
    if not c:
        return None
    grid = {(x[0], x[1]): x[2:] for x in CE.cells(law)}
    ua, ub, va, vb = grid[c]
    n = CO.cell_counts(obj, law, kind)[c]
    tail = '够了' if n >= target else f'还差 {target - n} 集'
    return (f'位置：第 {c[1] + 1} 行（v{va:.0f}-{vb:.0f}）× 第 {c[0] + 1} 列'
            f'（u{ua:.0f}-{ub:.0f}）  该格 {n}/{target}（{tail}）')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--object', required=True)
    ap.add_argument('--target', type=int, default=4, help='episodes wanted per grid cell')
    ap.add_argument('--band', type=int, default=50, help='v band width in pixels')
    ap.add_argument('--band-target', type=int, default=4, help='episodes wanted per v band')
    ap.add_argument('--source', default='any', choices=['any', 'dagger', 'manual', 'expert'])
    ap.add_argument('--quiet', action='store_true', help='one line only')
    ap.add_argument('--need-v', default=None, metavar='LO-HI',
                    help='the v band this collection targets, e.g. 100-200: print how many exist '
                         'there and how many are still wanted')
    ap.add_argument('--need-n', type=int, default=0, help='episodes wanted in --need-v')
    args = ap.parse_args()

    kind = None if args.source == 'any' else args.source
    place = CO.episode_placements(args.object, kind)
    bands: dict[int, int] = {}
    for v in (v for _, v in place.values()):
        bands[int(v // args.band)] = bands.get(int(v // args.band), 0) + 1

    total = len(place)
    target = None
    if args.need_v:
        lo, hi = (float(x) for x in args.need_v.replace('~', '-').split('-'))
        n = sum(1 for _, v in place.values() if lo <= v < hi)
        target = (lo, hi, n)
    short = [(b * args.band, (b + 1) * args.band, n) for b, n in sorted(bands.items())
             if n < args.band_target]
    if args.quiet:
        print(render_grid(args.object, args.target, kind, total), flush=True)
        if target:
            lo, hi, n = target
            left = max(0, args.need_n - n)
            print(f'   本次目标 v{lo:.0f}-{hi:.0f}：已有 {n} 集'
                  + (f'，还差 {left} 集' if left else '，已够'), flush=True)
        miss = ', '.join(f'v{a}-{b} 差{args.band_target - n}' for a, b, n in short) or '满'
        print(f'   v 分档缺口：{miss}', flush=True)
        return

    law = json.loads(CE.E.LAW.read_text())
    grid = {(c[0], c[1]): c[2:] for c in CE.cells(law)}
    counts = CO.cell_counts(args.object, law, kind)
    print(f'\n{args.object}  已有 {total} 集（{args.source}）  每格目标 {args.target}', flush=True)
    for j in range(3):
        cells = []
        for i in range(3):
            ua, ub = grid[(i, j)][0], grid[(i, j)][1]
            c = counts[(i, j)]
            cells.append(f'u{ua:.0f}-{ub:.0f}: {c}/{args.target}{"" if c >= args.target else f" 差{args.target - c}"}')
        print(f'   v{grid[(0, j)][2]:.0f}-{grid[(0, j)][3]:.0f}  ' + ' | '.join(cells), flush=True)
    if bands:
        line = [f'v{b * args.band}-{(b + 1) * args.band}: {n}'
                + ('' if n >= args.band_target else f' 差{args.band_target - n}')
                for b, n in sorted(bands.items())]
        print(f'   v 分档（目标各 {args.band_target}）：' + ' | '.join(line), flush=True)
    if target:
        lo, hi, n = target
        left = max(0, args.need_n - n)
        print(f'   本次目标 v{lo:.0f}-{hi:.0f}：已有 {n} 集'
              + (f'，还差 {left} 集' if left else '，已够'), flush=True)
    else:
        print('   v 分档：还没有任何带 u/v 的集', flush=True)


if __name__ == '__main__':
    main()
