#!/usr/bin/env python3
"""Objective servo check without a microphone: does the jaw hold its position quietly?

    python3 scripts/servo_quiet_check.py                 # 300 ↔ 350, 3 rounds
    python3 scripts/servo_quiet_check.py --targets 300,325,350 --rounds 3

A servo that "buzzes" usually hunts around its target: the read-back jitters by several
pulses even though nothing is commanded. This measures that directly (std and peak-to-peak
of 30 samples after each move) and also reports at-rest noise for the other axes.

Reference values measured 2026-11-14 at rest: ID1 std 0.31, range 312-314.
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from step_client import StepChannel          # noqa: E402


def sample(ch, n=30, gap=0.02):
    vals = []
    for _ in range(n):
        a, _ = (ch.call({'cmd': 'state'}).get('axes'), None)
        if a:
            vals.append(a)
        time.sleep(gap)
    return {k: np.array([v[k] for v in vals]) for k in '123456'} if vals else {}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--targets', default='300,350')
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--settle', type=float, default=0.8, help='seconds to wait after a move')
    ap.add_argument('--rest-only', action='store_true',
                    help='only sample at rest (no motion) and exit 1 if any axis jitters')
    args = ap.parse_args()
    targets = [int(t) for t in args.targets.split(',')]

    with StepChannel() as ch:
        at_rest = sample(ch, 20)
        bad = []
        if at_rest:
            print('静止（未下令）：')
            for k, v in at_rest.items():
                flag = ''
                if v.std() > 2.0 or (v.max() - v.min()) > 6:
                    flag = '  ← 在抖'
                    bad.append(k)
                print(f'  ID{k} {v.mean():6.1f}  std {v.std():4.2f}  范围 {v.min()}-{v.max()}{flag}')
        if args.rest_only:
            if bad:
                print(f'!! 静止时 ID{",".join(bad)} 抖动偏大')
                return 1
            print('静止稳定')
            return 0
        for r in range(1, args.rounds + 1):
            for t in targets:
                rep = ch.call({'cmd': 'open', 'to': t, 'tolerance': 4})
                got = (rep.get('after') or {}).get('1')
                time.sleep(args.settle)
                s = sample(ch, 30)
                if not s:
                    continue
                v = s['1']
                flag = ''
                if v.std() > 3 or (v.max() - v.min()) > 8:
                    flag = '  ← 在抖（可能是噪声源）'
                print(f'  第{r}轮 目标 {t:4d} → 到位 {got:>4} 后 30 次采样：'
                      f'均值 {v.mean():6.1f}  std {v.std():4.2f}  范围 {v.min()}-{v.max()}{flag}')
        ch.call({'cmd': 'open', 'to': 313, 'tolerance': 8})
        print('已回 313')


if __name__ == '__main__':
    raise SystemExit(main() or 0)
