#!/usr/bin/env python3
"""Does the arm return to HOME accurately, every time? (no object, no table contact)

    python3 scripts/home_repeat.py --rounds 3 --down 450

Each round: apply one publish to HOME (what run_v2 now does), read back, then go down to
`--down` on ID5 and back. Prints the error per axis, so a systematic short-fall on the way UP
(load) is distinguishable from a dead-band residual (control artifact).
"""
from __future__ import annotations

import argparse
import sys
import time

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from run_recorded_sequence import read_axes          # noqa: E402
from step_client import StepChannel                 # noqa: E402

HOME = {'1': 313, '2': 500, '3': 113, '4': 830, '5': 595, '6': 500}


def go_home(ch, tol=20, attempts=2):
    for _ in range(attempts):
        cur, _ = read_axes(ch, quiet=True)
        if cur is None:
            return None
        d = {k: HOME[k] - int(cur[k]) for k in ('2', '3', '4', '5', '6')
             if abs(HOME[k] - int(cur[k])) > 6}
        if not d:
            return cur
        ch.call({'cmd': 'apply', 'deltas': d, 'max_step': 400, 'tolerance': tol, 'duration': 2.0})
    return read_axes(ch, quiet=True)[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--down', type=int, default=450, help='ID5 target for the trip down')
    args = ap.parse_args()

    with StepChannel() as ch:
        print('起点', read_axes(ch, quiet=True)[0])
        for r in range(1, args.rounds + 1):
            t0 = time.time()
            ch.call({'cmd': 'apply', 'deltas': {'5': args.down - 595, '4': 690 - 830},
                     'max_step': 300, 'tolerance': 20, 'duration': 1.5})
            mid = read_axes(ch, quiet=True)[0]
            t1 = time.time()
            got = go_home(ch)
            t2 = time.time()
            if not got:
                print('读不到')
                continue
            err = {k: int(got[k]) - HOME[k] for k in ('2', '3', '4', '5', '6')}
            print(f'  第{r}轮  下去 {(t1 - t0)*1000:.0f} ms (ID5 {mid["5"] if mid else "?"})'
                  f'  回 HOME {(t2 - t1):.1f}s  '
                  + ' '.join(f'{k}{v:+d}' for k, v in err.items()))


if __name__ == '__main__':
    main()
