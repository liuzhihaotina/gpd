#!/usr/bin/env python3
"""Sweep the gripper open/closed and listen for servo noise — no object, no table contact.

    python3 scripts/gripper_sweep.py                # 200 → 450 in 50-pulse steps
    python3 scripts/gripper_sweep.py --small        # 10-pulse steps (smoother, quieter)
    python3 scripts/gripper_sweep.py --from 280 --to 400 --step 20

At every stop it prints the commanded target and the value read back. If the read-back
oscillates (e.g. 350→344→352) the servo is hunting; if the noise only appears in one band
there is mechanical interference there. Press x at a prompt to stop and stay put.
"""
from __future__ import annotations

import argparse
import sys

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

from step_client import StepChannel          # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--from', dest='lo', type=int, default=200)
    ap.add_argument('--to', dest='hi', type=int, default=450)
    ap.add_argument('--step', type=int, default=50)
    ap.add_argument('--small', action='store_true', help='10-pulse steps')
    ap.add_argument('--tolerance', type=int, default=8)
    ap.add_argument('--repeat', type=int, default=1,
                    help='walk lo→hi→lo this many times; read-backs are compared per target')
    ap.add_argument('--quiet', action='store_true', help='no per-step prompt, just the table')
    ap.add_argument('--pair', default='',
                    help='jump straight between two values, e.g. --pair 300,350 (single jumps, '
                         'not a staircase). Combined with --repeat N.')
    args = ap.parse_args()
    if args.small:
        args.step = 10

    if args.pair:
        a, b = (int(x) for x in args.pair.replace(' ', '').split(','))
        with StepChannel() as ch:
            start = (ch.call({'cmd': 'state'}).get('axes') or {}).get('1')
            print(f'起点 ID1={start}：在 {a} 和 {b} 之间直接跳变 {args.repeat} 轮')
            seen_a, seen_b = [], []
            for i in range(args.repeat):
                for t, bucket in ((a, seen_a), (b, seen_b)):
                    r = ch.call({'cmd': 'open', 'to': t, 'tolerance': args.tolerance})
                    got = (r.get('after') or {}).get('1')
                    bucket.append(got)
                    print(f'  [{i + 1}/{args.repeat}] {a}→{b} 跳到 {t:4d} → 实测 {got}'
                          f'  ({r.get("status")})', flush=True)
                    if not args.quiet:
                        ans = input('  声音：回车=正常 / s=有滋滋 / x=停 > ').strip().lower()
                        if ans == 'x':
                            print('  停住，不再动')
                            return
                        if ans == 's':
                            print('  !! 记下这句，说明这次跳变有声音')
            for name, vals in ((a, [v for v in seen_a if v]), (b, [v for v in seen_b if v])):
                if vals:
                    print(f'  {name}: 实测 {min(vals)}-{max(vals)}，抖动 {max(vals) - min(vals)}')
            ch.call({'cmd': 'open', 'to': start, 'tolerance': args.tolerance})
            print(f'  已回 {start}')
        return

    targets = list(range(args.lo, args.hi + 1, args.step))
    seen = {t: [] for t in targets}
    with StepChannel() as ch:
        start = (ch.call({'cmd': 'state'}).get('axes') or {}).get('1')
        print(f'起点 ID1={start}，{args.lo}→{args.hi} 步长 {args.step}，重复 {args.repeat} 轮')
        for rep in range(args.repeat):
            order = targets + targets[-2::-1]          # 去程 + 回程
            for t in order:
                r = ch.call({'cmd': 'open', 'to': t, 'tolerance': args.tolerance})
                got = (r.get('after') or {}).get('1')
                seen[t].append(got)
                if not args.quiet:
                    print(f'  [{rep + 1}/{args.repeat}] 目标 {t:4d} → 实测 {got}'
                          f'  ({r.get("status")})', flush=True)
                    ans = input('  声音：回车=正常 / s=有滋滋 / x=停 > ').strip().lower()
                    if ans == 'x':
                        print('  停住，不再动')
                        return
                    if ans == 's':
                        print('  !! 记下这个位置，可能是机械干涉')
        print(f'\n{"目标":>6s} {"次数":>4s} {"实测范围":>12s} {"抖动":>5s}')
        for t in targets:
            vals = [v for v in seen[t] if v is not None]
            if not vals:
                continue
            spread = max(vals) - min(vals)
            flag = '  ← 抖动' if spread > 4 else ''
            print(f'{t:6d} {len(vals):4d} {min(vals):5d}-{max(vals):<6d} {spread:5d}{flag}')
        ch.call({'cmd': 'open', 'to': start, 'tolerance': args.tolerance})
        print(f'\n已回 {start}')


if __name__ == '__main__':
    main()
