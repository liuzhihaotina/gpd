#!/usr/bin/env python3
"""Grasp by two measured laws instead of a learned policy.

Why: the learned policy has the right shape but no notion of *when to stop*.  Its
per-step deltas are doses, and 16 steps of a dose overshoot the demonstrated total
by 1.6-8x (measured 2026-10-31: at u=173 the model asked for 744 pulse of ID6
where 109 were needed).  These two laws come straight from 11 successful lateral
episodes and are self-terminating: the executor takes a fraction of what is still
missing, so it converges on its own.

    ID6_target = 710 - 0.590 * u0      residual 5 pulse   (u0 = block x at home)
    ID5_target = 519 - 0.730 * w0      residual 13 pulse  (w0 = block width at home)
    ID4_target = 856                   residual 7 pulse
    ID3_target = 237 - 0.009 * u0      residual 19 pulse

ID2 is deliberately excluded: it follows the block's *orientation*, not its
lateral offset (same u produced ID2 swings from -71 to +133 pulse), so it stays a
human decision.  Same for the width/height family: these numbers are only valid
for the same wooden block at the same distance from the base.

Usage
-----
    python3 scripts/law_run.py --dry-run         # print targets, do not move
    python3 scripts/law_run.py                   # move, then stop (gripper open)
    python3 scripts/law_run.py --close           # move, then close the gripper
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_recorded_sequence import move_to, read_axes          # noqa: E402
from step_client import StepChannel                           # noqa: E402

OUT = Path('/ws/tools/pure_vision_grasp/data/law_runs')
TOL = {'3': 12, '4': 12, '5': 12, '6': 8}
CLOSE_TO = 530


def targets_from(u0, w0):
    return {'3': round(237 - 0.009 * u0), '4': 856,
            '5': round(519 - 0.730 * w0), '6': round(710 - 0.590 * u0)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--steps', type=int, default=14)
    # 0.5 的增益会被 move_to 的死区吃掉：剩余 15 pulse → 请求 7 → 跳过（容差 8），
    # 2026-10-31 实测就卡在"剩余 15/22/21/11 都不动"原地打转，最后空夹 ID1=516。
    # 所以默认直接走剩余的 100%，让每个请求都大于死区。
    parser.add_argument('--gain', type=float, default=1.0, help='每步走剩余量的比例')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--close', action='store_true', help='到位后闭合夹爪')
    parser.add_argument('--depth-dv', type=float, default=None,
                        help='深度改用 dv 判据：dv = 木块中心在指尖中点下方多少像素。'
                             '所有成功集的抓取位 dv 都在 21–51，取 30 作为停点。'
                             '好处是不依赖起点位形（w 判据依赖相机高度，'
                             '2026-10-31 起点 ID3 偏 34 pulse 就让 w 判据错了 40 pulse）')
    args = parser.parse_args(argv)

    run_dir = OUT / time.strftime('law_%Y%m%d_%H%M%S')
    run_dir.mkdir(parents=True, exist_ok=True)
    log = (run_dir / 'steps.jsonl').open('a')

    with StepChannel() as channel:
        features = channel.call({'cmd': 'features'})
        axes, why = read_axes(channel)
        if axes is None:
            raise SystemExit('bus_silent:' + str(why))
        u0, w0 = features.get('u'), features.get('w')
        if u0 is None or w0 is None:
            raise SystemExit('看不到木块（u/w 为 None），先让机械臂回 home 并确认画面里有木块')
        goal = targets_from(u0, w0)
        print(f'起点 u={u0:.1f} w={w0:.0f}  位形 {axes}')
        print('目标位形: ' + '  '.join(f'{k}={v}' for k, v in goal.items()), flush=True)

        for step in range(args.steps):
            axes, why = read_axes(channel)
            if axes is None:
                print('总线静默，停止'); break
            features = channel.call({'cmd': 'features'})
            remaining = {k: goal[k] - int(axes[k]) for k in goal}
            print(f'[{step:02d}] 3={axes["3"]:>4} 4={axes["4"]:>4} 5={axes["5"]:>4} 6={axes["6"]:>4} '
                  f'| 剩余 ' + ' '.join(f'{k}:{v:+d}' for k, v in remaining.items())
                  + f' | u={features.get("u")} w={features.get("w")}', flush=True)
            log.write(json.dumps({'step': step, 'axes': axes, 'remaining': remaining,
                                  'u': features.get('u'), 'w': features.get('w')},
                                 ensure_ascii=False) + '\n')
            if args.depth_dv is not None:
                dv = features.get('dv')
                # dv 越大 = 夹爪越高，所以要"往下压"，剩余量取负；
                # 1.216 px/pulse 是 A1 探针实测的 dv/dp5
                #
                # 但 dv 只在近处可信：2026-10-31 实测 ID5 还在 519（离目标差 78 pulse）、
                # 指尖刚进画面时 dv 就读到 30，于是误判到位、空夹 ID1=514。
                # 所以加两个必要条件：木块足够近（w≥140）且 dv 已进入区间。
                w_now = features.get('w') or 0
                close_enough = dv is not None and dv <= args.depth_dv + 10 and w_now >= 140
                if close_enough:
                    remaining['5'] = 0
                elif dv is None:
                    remaining['5'] = None
                else:
                    # 固定下降 30 pulse：按 dv 换算的余量四舍五入后会落到 12，
                    # 正好等于 TOL['5']，被判"已到位"而空夹（2026-10-31 实测两次）。
                    remaining['5'] = -30
            if all(remaining[k] is not None and abs(remaining[k]) <= TOL[k] for k in goal):
                print('已到目标位形')
                break
            target = {int(k): int(axes[k]) + int(round(remaining[k] * args.gain))
                      for k in goal if remaining[k] is not None}
            if args.dry_run:
                print('   (dry-run) 本步会走到', target)
                break
            status = move_to(channel, target, chunk=20, sink=None, tolerance=4)
            if status == 'BUS_SILENT':
                print('总线静默，停止'); break

        if args.close and not args.dry_run:
            print('闭合夹爪 →', CLOSE_TO)
            reply = channel.call({'cmd': 'open', 'to': CLOSE_TO, 'tolerance': 16})
            print('闭合结果 ID1 =', (reply.get('after') or {}).get('1'), reply.get('status'))
            log.write(json.dumps({'closed': (reply.get('after') or {}).get('1')}) + '\n')
        print('结束位形:', read_axes(channel)[0])
        print('日志:', run_dir)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
