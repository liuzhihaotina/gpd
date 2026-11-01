#!/usr/bin/env python3
"""Grasp by probing with the gripper instead of estimating depth from the camera.

Why this exists
---------------
Four attempts to decide "how deep is deep enough" from the wrist camera failed on
2026-10-30/31: the width `w` saturates, `dv` breaks once the fingertips fill the
frame, and the learned models either under-shoot (hover, empty close) or
over-shoot (126 pulse in one step, straight into the table).  A monocular camera
looking straight down at the object it is about to touch simply does not resolve
the last centimetre.

What the literature does instead (Agent Reach search, 2026-10-31): Robotiq's own
grippers detect an object from **position and force feedback, no tactile sensor**,
and "contact from motor current" work shows joint positions alone can reveal
whether something is between the jaws.  We have no current sensor, but we do have
the gripper position `ID1`, and in this project it separates cleanly:

    ID1 503-508  -> closed on the object      (every successful episode)
    ID1 513-516  -> closed on nothing         (every empty close)

So depth becomes a binary search instead of a prediction: descend a fixed
12 pulse, close, read ID1; if empty, open, descend again.  Worst case is 5 probes
= 60 pulse of extra travel, versus the 110 pulse overshoot that hit the table.

Usage
-----
    python3 scripts/probe_grasp.py --dry-run
    python3 scripts/probe_grasp.py                 # stop after a gripped probe
    python3 scripts/probe_grasp.py --lift 40       # also lift ID3 by 40 to verify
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

OUT = Path('/ws/tools/pure_vision_grasp/data/probe_runs')
OPEN_TO, CLOSE_TO = 300, 530
GRIPPED_MAX = 509          # <= this means the jaws met an object
# 每次探针之间下降多少。ID5 的死区实测 15-25 pulse，用 12 时请求被跳过、深度原地不动
# （2026-10-31 实测 4 次探针 ID5 一直是 469），必须大于死区。
DESCENT = 25


def estimate_block_angle(image_bytes):
    """Red-block principal axis, folded into (-45, 45].

    A parallel jaw is symmetric under 180°, and the block's own outline is
    symmetric under 90°, so only the angle modulo 90 matters.  Measured
    2026-10-31: the raw PCA angle was -58.5 deg, which is +31.5 deg after folding.
    """
    import io
    import math
    import numpy as np
    from PIL import Image
    image = Image.open(io.BytesIO(image_bytes)).convert('RGB')
    a = np.asarray(image).astype(np.int16)
    mask = (a[:, :, 0] > 90) & (a[:, :, 0] - a[:, :, 1] > 40) & (a[:, :, 0] - a[:, :, 2] > 40)
    ys, xs = np.nonzero(mask)
    if len(xs) < 500:
        return None
    x = xs - xs.mean()
    y = ys - ys.mean()
    vals, vecs = np.linalg.eigh(np.cov(np.stack([x, y])))
    v = vecs[:, int(np.argmax(vals))]
    angle = math.degrees(math.atan2(v[1], v[0]))
    while angle > 45:
        angle -= 90
    while angle <= -45:
        angle += 90
    return angle


def targets_from(u0, w0):
    """Ground truth from three manual alignments on 2026-10-31 (data/ground_truth):
    the aligned pose was ID3 273-274 in all three, independent of lateral offset and
    of ID2, while ID6 followed 710 - 0.590*u (measured 536 where the law predicted
    541).  The older ID3 formula (237 - 0.009*u ~ 234) was 39 pulse too low and left
    the jaws in front of the block."""
    return {'3': 273, '4': 856,
            '5': round(519 - 0.730 * w0), '6': round(710 - 0.590 * u0)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--probes', type=int, default=5)
    parser.add_argument('--lift', type=int, default=0)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--min-id5', type=int, default=405,
                        help='深度下限。手动对位实测 ID5=413，历史成功集最深 426')
    parser.add_argument('--min-id5-start', type=int, default=520,
                        help='起点 ID5 必须高于这个值，防止拿失败后的位形当起点')
    parser.add_argument('--id2-auto', action='store_true',
                        help='从图像估计木块转角并自动设 ID2（折叠到 ±45°，平行夹爪只需模 90）')
    parser.add_argument('--id2', type=int, default=None,
                        help='腕部转角（绝对值）。木块转过 θ°，用 500 + 380*θ/90；'
                             '500=0°、563=15°、627=30°、437=-15°、373=-30°。'
                             '不转会导致指尖抓在棱边上（2026-10-31 实测左指抓棱边）')
    parser.add_argument('--pre-w', type=float, default=140,
                        help='先降到 w 到这个值再开始探针（避免从高空一路闭爪）')
    args = parser.parse_args(argv)

    run_dir = OUT / time.strftime('probe_%Y%m%d_%H%M%S')
    run_dir.mkdir(parents=True, exist_ok=True)
    log = (run_dir / 'steps.jsonl').open('a')

    with StepChannel() as channel:
        f = channel.call({'cmd': 'features'})
        axes, why = read_axes(channel)
        if axes is None:
            raise SystemExit('bus_silent:' + str(why))
        u0, w0 = f.get('u'), f.get('w')
        if u0 is None or w0 is None:
            raise SystemExit('看不到木块（u/w 为 None）')

        # 起点闸门：公式假设从 home 起步（那时 w≈100、ID5≈595）。
        # 2026-10-31 用上一次失败留下的位形（w=271、ID5=333）当起点，
        # 目标被算成 ID5=321，直接把夹爪压进桌面。
        if w0 > 150 or int(axes['5']) < int(args.min_id5_start):
            raise SystemExit(f'起点不对：w={w0:.0f}（应 ≤150）、ID5={axes["5"]}（应 ≥{args.min_id5_start}）。'
                             f'先把机械臂回 home 再跑。')
        goal = targets_from(u0, w0)
        goal['5'] = max(goal['5'], args.min_id5)      # 对位阶段也不许低于深度下限
        print(f'起点 u={u0:.1f} w={w0:.0f}  位形 {axes}')
        print('横向/高度目标: ' + '  '.join(f'{k}={v}' for k, v in goal.items()), flush=True)
        if args.dry_run:
            print('(dry-run) 不动作'); return 0

        # ID2 必须在高处转：贴到木块高度再转腕，两指会扫过木块把它推走
        if args.id2_auto:
            import base64
            reply = channel.call({'cmd': 'rgb'})
            angle = estimate_block_angle(base64.b64decode(reply['image_b64'])) \
                if reply.get('image_b64') else None
            if angle is None:
                print('  估角失败（红色像素不足），ID2 保持不动')
            else:
                args.id2 = int(round(500 + 380 * angle / 90))
                print(f'  图像估木块转角 {angle:+.1f}° → ID2 {args.id2}', flush=True)
        if args.id2 is not None:
            print(f'先转 ID2 → {args.id2}（{ (args.id2-500)*90/380:+.0f}°）', flush=True)
            move_to(channel, {'2': args.id2}, chunk=15, sink=None, tolerance=6)
        move_to(channel, {int(k): v for k, v in goal.items()}, chunk=20, sink=None, tolerance=6)
        axes = read_axes(channel)[0]
        f = channel.call({'cmd': 'features'})
        print(f'对位后 3={axes["3"]} 4={axes["4"]} 5={axes["5"]} 6={axes["6"]}  u={f.get("u")} w={f.get("w")}', flush=True)

        # 前后方向闭环：dv = 木块中心相对指尖中点的纵向像素差。
        # 成功集的抓取位 dv 在 21–51，这里瞄 30。dv/dID3 ≈ 1.6–2.0 px/pulse。
        # 没有这一步时 2026-10-31 实测 dv=114：夹爪停在木块前方，连闭 5 次全空夹。
        for round_ in range(8):
            f = channel.call({'cmd': 'features'})
            dv = f.get('dv')
            if (f.get('w') or 0) >= 150:
                print(f'  w={f.get("w")} 已近距，停止用 ID3 调 dv（避免继续下压）', flush=True)
                break
            if dv is None:
                print('  dv 读不到，跳过前后闭环'); break
            axes = read_axes(channel)[0]
            err = dv - 30
            if abs(err) <= 20:
                print(f'  前后已到位 dv={dv:.0f}（目标 30±20）', flush=True)
                break
            step = int(round(err / 1.8 * 0.8))      # 0.8 的增益，避免来回
            step = max(-20, min(20, step))
            target = {'3': int(axes['3']) + step}
            print(f'  dv={dv:.0f} → ID3 {axes["3"]}{step:+d}', flush=True)
            status = move_to(channel, target, chunk=20, sink=None, tolerance=4)
            if status == 'BUS_SILENT':
                break
        axes = read_axes(channel)[0]
        f = channel.call({'cmd': 'features'})
        print(f'前后闭环后 3={axes["3"]} dv={f.get("dv")} u={f.get("u")} w={f.get("w")}', flush=True)

        # 对位后如果看不到木块，说明夹爪根本不在木块上方 —— 这时闭爪只会空夹，
        # 继续下降只会压桌面。直接退出（2026-10-31 实测对位后 u/w 全为 None，仍闭了 4 次）。
        if f.get('u') is None or f.get('w') is None:
            raise SystemExit('对位后看不到木块：夹爪不在木块上方，停止。'
                             '先确认木块位置，或降低 --pre-w 重试。')

        # 先降到最近距离附近，避免在半空就开始闭爪
        for _ in range(12):
            f = channel.call({'cmd': 'features'})
            w = f.get('w') or 0
            if w >= args.pre_w:
                break
            axes = read_axes(channel)[0]
            goal5 = int(axes['5']) - 15
            if goal5 < args.min_id5:
                print(f'  已到深度下限 ID5={axes["5"]}（下限 {args.min_id5}），不再下压', flush=True)
                break
            move_to(channel, {'5': goal5}, chunk=15, sink=None, tolerance=6)
        print(f'进入探针阶段 w={f.get("w")}  ID5={read_axes(channel)[0]["5"]}', flush=True)

        for probe in range(1, args.probes + 1):
            reply = channel.call({'cmd': 'open', 'to': CLOSE_TO, 'tolerance': 16})
            id1 = (reply.get('after') or {}).get('1')
            axes = read_axes(channel)[0]
            f = channel.call({'cmd': 'features'})
            row = {'probe': probe, 'id1': id1, 'axes': axes, 'w': f.get('w'), 'u': f.get('u')}
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
            print(f'探针 {probe}: 闭爪 ID1={id1}  ID5={axes["5"]}  w={f.get("w")}  '
                  + ('→ 夹到物体' if id1 is not None and id1 <= GRIPPED_MAX else '→ 空夹'), flush=True)
            if id1 is not None and id1 <= GRIPPED_MAX:
                if args.lift:
                    print(f'抬升验证：ID3 −{args.lift}')
                    move_to(channel, {'3': int(axes['3']) - args.lift}, chunk=15, sink=None, tolerance=6)
                    after = read_axes(channel)[0]
                    f2 = channel.call({'cmd': 'features'})
                    print(f'  抬升后 ID3={after["3"]}  y_top={f2.get("y_top")}（跟着动 = 抓到）')
                print('结束：夹住了')
                return 0
            # 空夹：张开，再降 12 pulse 继续探
            channel.call({'cmd': 'open', 'to': OPEN_TO, 'tolerance': 16})
            next5 = int(axes['5']) - DESCENT
            if next5 < args.min_id5:
                print(f'  已到深度下限 ID5={axes["5"]}，停止探针', flush=True)
                break
            move_to(channel, {'5': next5}, chunk=DESCENT, sink=None, tolerance=6)
        print('探针用尽仍未夹到 —— 停下，交给人')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
