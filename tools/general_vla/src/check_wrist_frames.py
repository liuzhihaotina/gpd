#!/usr/bin/env python3
"""check_wrist_frames.py — 腕部相机到底有没有出图（话题存在 ≠ 有帧）。

走采集用的同一条通道（step_client → resident_step_server → grab_rgb），
所以它检的是"采集时真的能拿到图"这件事，而不是 ROS 层面"话题在不在"。

输出一行：OK / NO_FRAME / CHANNEL_FAIL / TIMEOUT
退出码：0 = 有帧，非 0 = 没帧（可直接用于脚本判断）
"""
from __future__ import annotations
import sys

PURE = '/home/dir/ws/tools/pure_vision_grasp'
sys.path.insert(0, f'{PURE}/scripts')


def main() -> int:
    try:
        from step_client import StepChannel
    except Exception as exc:                                   # noqa: BLE001
        print(f'CHANNEL_FAIL {exc}')
        return 2
    try:
        with StepChannel() as ch:
            f = ch.call({'cmd': 'features'})
    except Exception as exc:                                   # noqa: BLE001
        print(f'CHANNEL_FAIL {type(exc).__name__}')
        return 2
    status = f.get('status')
    ok = f.get('ok') is not False and status not in (None, 'NO_FRAME')
    print('OK' if ok else 'NO_FRAME')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
