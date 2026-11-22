#!/usr/bin/env python3
"""Centre the gripper over ANY object using the D435i + a one-off background shot, then close.

    python3 scripts/servo_align.py --dry-run        # centre only, do not close
    python3 scripts/servo_align.py                  # centre, close, lift

Prerequisites: `python3 scripts/scene_bg.py --capture` with an empty table.

Why background subtraction: with a pure depth-threshold detector the object competed with the
power strip and the cables (20 frames: centre sigma 30 px ≈ 14 mm, range 42 mm — the same size
as the 42 mm error we were fixing). Against a background shot the same 20 frames give sigma
2.3 px ≈ 1.1 mm, a 27x improvement, so a closed loop finally makes sense.

Safety rules baked in (two incidents on 2026-11-22 came from skipping them):
  * every move is RELATIVE and resolved against the freshly read pose
  * |step| <= 60 pulses, ID5 never below 320 while servoing
  * a move that produces no motion twice in a row aborts (dead band / table contact)
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

from align_probe import camera_fx, gripper_tip                          # noqa: E402
from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once             # noqa: E402
import scene_bg as SB                                                    # noqa: E402

ID5_MIN_SERVO = 320
MAX_STEP = 60


def measure(node, k, bg_depth, min_area=300):
    rgb = grab_once(node, COLOR_TOPIC, 'rgb')
    depth = grab_once(node, DEPTH_TOPIC, 'depth')
    if rgb is None or depth is None:
        return None, None
    depth = np.asarray(depth, np.float32)
    objs, _ = SB.find_objects(rgb, depth, k, {'depth': bg_depth},
                              min_area=min_area, d_mm=8.0)
    if not objs:
        return None, None
    o = objs[0]
    tip = gripper_tip(rgb, depth, near_uv=(o['u'], o['v']))
    if tip is None or not tip.get('depth'):
        return o, None
    return o, tip


def delta_mm(o, tip, k):
    fx, fy, cx, cy = k
    p_obj = np.array([(o['u'] - cx) * o['depth'] / fx,
                      (o['v'] - cy) * o['depth'] / fy, o['depth']])
    p_tip = np.array([(tip['u'] - cx) * tip['depth'] / fx,
                      (tip['v'] - cy) * tip['depth'] / fy, tip['depth']])
    d = (p_tip - p_obj) * 1000.0
    return float(d[0]), float(d[2]), float(d[1])      # lateral, depth, vertical


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tol-mm', type=float, default=12.0)
    ap.add_argument('--iters', type=int, default=8)
    ap.add_argument('--probe', type=int, default=25)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--lift-pulses', type=int, default=60)
    ap.add_argument('--servo-id5', type=int, default=420,
                    help='在这一 ID5 高度上做横向对准（低于它舵机推不动）')
    args = ap.parse_args()

    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('servo_align')
    k = camera_fx(node)
    if k is None:
        raise SystemExit('读不到 camera_info')
    if not SB.BG.exists():
        raise SystemExit('没有背景文件：先清空桌面跑 scene_bg.py --capture')
    bg_depth = np.load(SB.BG)['depth']

    from step_client import StepChannel
    from run_recorded_sequence import move_to, read_axes

    def axes_now():
        a, _ = read_axes(ch, quiet=True)
        return {kk: int(a[kk]) for kk in a} if a else None

    def move_rel(d, tag=''):
        cur = axes_now()
        if cur is None:
            raise SystemExit('读不到位形')
        tgt = {}
        for kk, dv in d.items():
            if abs(dv) > MAX_STEP:
                raise SystemExit(f'拒绝：ID{kk} 步长 {dv:+.0f} 超 {MAX_STEP}')
            tgt[kk] = int(round(cur[kk] + dv))
            if kk == '5' and tgt[kk] < ID5_MIN_SERVO:
                raise SystemExit(f'拒绝：ID5 会降到 {tgt[kk]}（下限 {ID5_MIN_SERVO}）')
        before = dict(cur)
        move_to(ch, tgt, chunk=15)
        time.sleep(0.25)
        after = axes_now() or before
        moved = {kk: after[kk] - before[kk] for kk in tgt}
        print(f'     移动{tag} ' + ' '.join(f'ID{k}{v:+.0f}→{after[k]}' for k, v in tgt.items())
              + '  实际 ' + ' '.join(f'{v:+d}' for v in moved.values()))
        return before, after, moved

    with StepChannel() as ch:
        cur = axes_now()
        start_id5 = cur['5']
        # At the model's close pose ID5 ≈ 280-320 the servos refuse to move under load;
        # correct laterally higher up, then come back down by the same amount.
        lift = 0
        if start_id5 < args.servo_id5:
            lift = min(MAX_STEP, args.servo_id5 - start_id5)
            print(f'先抬 {lift} pulse 到 ID5≈{start_id5 + lift}（横向在此高度修正）')
            _, after, moved = move_rel({'5': lift}, '（抬升）')
            if moved['5'] < 10:
                raise SystemExit('抬不起来：舵机没动，停止（检查是否压到桌面）')

        o, tip = measure(node, k, bg_depth)
        if o is None or tip is None:
            raise SystemExit('测不到物体或指尖：物体不在？背景过期？')
        lat, dep, ver = delta_mm(o, tip, k)
        print(f'起点：横向 {lat:+.1f} mm，纵深 {dep:+.1f} mm，竖直 {ver:+.1f} mm'
              f'（物体 {o["area"]}px 深度 {o["depth"]:.3f} m）')

        # probe the two gains once, at this height
        b0 = axes_now()
        move_rel({'6': args.probe}, '（探测6）'); a1 = axes_now()
        o1, t1 = measure(node, k, bg_depth)
        move_rel({'6': -args.probe}, '（回6）')
        move_rel({'4': args.probe}, '（探测4）')
        o2, t2 = measure(node, k, bg_depth); a2 = axes_now()
        move_rel({'4': -args.probe}, '（回4）')
        if None in (t1, t2, o2) or a1 is None or a2 is None:
            raise SystemExit('探测中丢失目标')
        g6 = (t1['u'] - tip['u']) * (o1['depth'] * 1000) / k[0] / (a1['6'] - b0['6'])
        g4 = ((t2['depth'] - t1['depth']) * 1000) / (a2['4'] - a1['4'])
        print(f'增益：ID6 {g6:+.2f} mm/pulse，ID4 {g4:+.2f} mm/pulse')
        if abs(g6) < 0.2 or abs(g4) < 0.2:
            raise SystemExit('增益太小（机械臂没动），停止')

        stall = 0
        for it in range(args.iters):
            o, tip = measure(node, k, bg_depth)
            if o is None or tip is None:
                print('  丢目标，停止'); break
            lat, dep, ver = delta_mm(o, tip, k)
            print(f'  {it+1}/{args.iters} 横向 {lat:+.1f}  纵深 {dep:+.1f}  竖直 {ver:+.1f} mm')
            if abs(lat) <= args.tol_mm:
                print('  横向已对准')
                break
            c6 = max(-35.0, min(35.0, -lat / g6))
            c4 = max(-35.0, min(35.0, -dep / g4 / 2))
            step = {}
            if abs(c6) >= 6:
                step['6'] = c6
            if abs(c4) >= 8:
                step['4'] = c4
            if not step:
                break
            before, after, moved = move_rel({kk: int(round(v)) for kk, v in step.items()}, '（伺服）')
            real = sum(abs(moved.get(kk, 0)) for kk in step)
            want = sum(abs(v) for v in step.values())
            if real < 0.4 * want:
                stall += 1
                print(f'     只走了 {real:.0f}/{want:.0f} pulse（{stall}/2）')
                if stall >= 2:
                    print('  连续两次走不动，停止')
                    break
            else:
                stall = 0
            if '6' in step:
                g6 = 0.5 * g6 + 0.5 * (-lat / max(1e-6, -lat / g6))  # keep sign, damp magnitude
            time.sleep(0.2)

        o, tip = measure(node, k, bg_depth)
        if o is not None and tip is not None:
            lat, dep, ver = delta_mm(o, tip, k)
            print(f'对准结果：横向 {lat:+.1f} mm '
                  f'{"✔" if abs(lat) <= args.tol_mm else "✘"}（判据 ±{args.tol_mm:.0f}）')

        if args.dry_run:
            print('--dry-run：不闭爪，也不降回去')
            node.destroy_node(); rclpy.shutdown(); return

        if lift:
            print(f'降回 {lift} pulse 到闭爪高度')
            move_rel({'5': -lift}, '（降回）')

        cur = axes_now(); id1 = int(cur['1'])
        for _ in range(12):
            tgt = min(640, id1 + 50)
            ch.call({'cmd': 'open', 'to': tgt, 'tolerance': 12})
            now = axes_now(); got = int(now['1']); adv = got - id1
            print(f'  闭爪 {id1} → {got}（目标 {tgt}，推进 {adv:+d}）')
            id1 = got
            if adv < 8 and tgt > 500:
                break
        print(f'闭爪停在 ID1 {id1}')
        if args.lift_pulses:
            move_rel({'5': args.lift_pulses}, '（抬升）')
            after = axes_now()
            print(f'抬升后 ID5 {after["5"]}，ID1 {after["1"]}（ID1 变大 = 滑落）')

    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
