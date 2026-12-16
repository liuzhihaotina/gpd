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
    import time
    r = {}
    try:
        with StepChannel() as ch:
            # 总线偶发静默（missing_axis）会自己恢复；读 3 次再判死，避免误触发
            # 26_servo_guard 重启 ROS（重启要十几秒，还打断采集节奏）
            for i in range(3):
                r = ch.call({'cmd': 'state'})
                axes = r.get('axes') or {}
                if len(axes) >= 6:
                    print('OK ' + ' '.join(f'{k}={axes[k]}' for k in sorted(axes, key=int)))
                    return 0
                if i < 2:
                    time.sleep((0.5, 1.5)[i] if i < 2 else 3)
    except Exception as exc:                                   # noqa: BLE001
        print(f'CHANNEL_FAIL {type(exc).__name__}')
        return 2
    print(f'NO_STATE status={r.get("status")} reason={r.get("reason")}')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
