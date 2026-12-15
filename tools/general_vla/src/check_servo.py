#!/usr/bin/env python3
"""check_servo.py — 读一次位形，判断舵机总线是否在应答（采集每集前用）。

exit 0 = OK；1 = NO_STATE（总线静默）；2 = CHANNEL_FAIL（通道起不来）
"""
from __future__ import annotations
import sys

sys.path.insert(0, '/home/dir/ws/tools/pure_vision_grasp/scripts')


def main() -> int:
    try:
        from step_client import StepChannel
    except Exception as exc:                                   # noqa: BLE001
        print(f'CHANNEL_FAIL import:{exc}')
        return 2
    try:
        with StepChannel() as ch:
            r = ch.call({'cmd': 'state'})
    except Exception as exc:                                   # noqa: BLE001
        print(f'CHANNEL_FAIL {type(exc).__name__}')
        return 2
    axes = r.get('axes') or {}
    if len(axes) >= 6:
        print('OK ' + ' '.join(f'{k}={axes[k]}' for k in sorted(axes, key=int)))
        return 0
    print(f'NO_STATE status={r.get("status")} reason={r.get("reason")}')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
