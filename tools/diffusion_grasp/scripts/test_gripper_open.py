#!/usr/bin/env python3
"""Find how far the gripper actually opens through the resident server.

Moves ONLY the gripper (ID1). On 2026-11-01 (run expert_runs/20261101_085008)
``open to 180`` read back 314 and the jaws did not move, although the calibration
table (/ws/docs/舵机值变化参考.md) gives 160 as fully open and the controller config
allows 0-1000. This steps the target down and reads back each time, so a lost
command (moves on the retry) can be told apart from a hard stop (stays at one value).

Ends by going back to 300. Anything held in the jaws will drop.

Usage:
    python3 scripts/test_gripper_open.py
"""
import json
import sys
import time

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from step_client import StepChannel  # noqa: E402

TARGETS = (300, 270, 240, 210, 180)


def main():
    if input('只动夹爪 ID1。夹爪里有东西会掉下来。确认后回车（q 退出）> ').strip().lower() == 'q':
        return 1
    rows = []
    with StepChannel() as ch:
        start = ch.call({'cmd': 'state'})['axes']['1']
        print(f'起始 ID1={start}')
        for target in TARGETS:
            for attempt in (1, 2):
                reply = ch.call({'cmd': 'open', 'to': target, 'tolerance': 8})
                time.sleep(0.5)
                settled = ch.call({'cmd': 'state'})['axes']['1']
                row = {'target': target, 'attempt': attempt, 'before': (reply.get('before') or {}).get('1'),
                       'after': (reply.get('after') or {}).get('1'), 'settled': settled,
                       'status': reply.get('status'), 'reason': reply.get('reason')}
                rows.append(row)
                print(json.dumps(row, ensure_ascii=False), flush=True)
                if abs(settled - target) <= 8:
                    break
        ch.call({'cmd': 'open', 'to': 300, 'tolerance': 16})
        print(f'回到 300 → ID1={ch.call({"cmd": "state"})["axes"]["1"]}')
    reached = [r['settled'] for r in rows]
    print(f'\n最开读回 ID1={min(reached)}（数值越小越开）')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
