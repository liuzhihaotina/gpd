#!/usr/bin/env python3
"""Touch the table with the gripper and record the table plane in the ROBOT frame.

    python3 scripts/table_calib.py                # 3 points around the workspace
    python3 scripts/table_calib.py --points 0.20,-0.05 0.20,0.05 0.26,0.0

Why: every collision we had came from assuming where the table is (the ID5 floor was a
pulse guess that dies as soon as the base moves or a suction cup raises the robot 8 mm).
FK is the robot's own kinematics, so measuring the contact height with FK gives a plane that
is valid *for this mounting*, and re-running this costs 2 minutes after any shift.

Output: data/table_plane_base.json  {"a","b","c","margin","fit_residual_mm","points"}
        z_table(x, y) = a*x + b*y + c   (metres, base frame)
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

import numpy as np
import arm_kinematics as K
from run_recorded_sequence import move_to, read_axes
from step_client import StepChannel

OUT = ROOT / 'data/table_plane_base.json'


def flex_ik(x, y, z, pitch_deg, window=12, step=2.0):
    for k in range(int(window / step) + 1):
        for sgn in ((1,) if k == 0 else (-1, 1)):
            p = K.ik(x, y, z, pitch_deg + sgn * k * step)
            if p is not None and all(0 <= v <= 1000 for v in p.values()):
                return p, pitch_deg + sgn * k * step
    return None, None


def touch_point(ch, x, y, z_start, z_min, pitch, step_mm=5.0):
    """Lower at (x, y) until the ARM STOPS FOLLOWING, not until FK looks wrong.

    The first version compared FK z with the commanded z; servo lag made that fire at
    45 mm on one point and 23 mm 10 cm away (2026-11-14 04:20). Contact is now two
    consecutive steps where the actual z falls < 1.5 mm while ≥ 4 mm was commanded.
    """
    pose, pitch = flex_ik(x, y, z_start, pitch)
    if pose is None:
        print(f'  ({x:.2f},{y:.2f}) 高位不可达，跳过')
        return None
    move_to(ch, {k: int(v) for k, v in pose.items()}, chunk=20, sink=None)
    time.sleep(0.2)

    z = z_start
    stalls, prev_z = 0, None
    contact = None
    while z > z_min:
        nxt = z - step_mm / 1000.0
        pose, pitch = flex_ik(x, y, nxt, pitch)
        if pose is None:
            break
        move_to(ch, {k: int(v) for k, v in pose.items()}, chunk=20, sink=None)
        time.sleep(0.15)                      # 让舵机走完再读
        cur, _ = read_axes(ch, quiet=True)
        if cur is None:
            break
        zc = K.fk(cur)[2]
        cmd_dz = (z - nxt) * 1000.0           # 命令下降多少 mm
        act_dz = (z - zc) * 1000.0            # 实际下降多少 mm
        print(f'    目标 z {nxt*1000:5.1f} mm → 实测 {zc*1000:5.1f} mm'
              f'（命令降 {cmd_dz:.0f}，实际降 {act_dz:.0f}）', flush=True)
        if act_dz < 1.5 and cmd_dz >= 4.0:
            stalls += 1
            if stalls >= 2:                   # 连续两次不跟 → 接触
                contact = zc
                break
        else:
            stalls = 0
        z = nxt
        prev_z = zc
    if contact is None:
        print(f'  ({x:.2f},{y:.2f}) 到 {z_min*1000:.0f} mm 仍未接触')
    else:
        print(f'  ({x:.2f},{y:.2f}) 接触高度 {contact*1000:.1f} mm')
    up, pitch2 = flex_ik(x, y, z_start, pitch)
    if up is not None:
        move_to(ch, {k: int(v) for k, v in up.items()}, chunk=20, sink=None)
    return contact


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--points', nargs='*', default=['0.20,-0.05', '0.20,0.05', '0.26,0.0'],
                    help='x,y in metres (base frame)')
    ap.add_argument('--z-start', type=float, default=0.06, help='start height above base plane')
    ap.add_argument('--z-min', type=float, default=0.005, help='never command below this')
    ap.add_argument('--pitch', type=float, default=140.0, help='tool pitch for the descent (deg)')
    args = ap.parse_args()

    pts = [tuple(float(v) for v in p.split(',')) for p in args.points]
    with StepChannel() as ch:
        start, why = read_axes(ch)
        if start is None:
            raise SystemExit(f'读不到位形：{why}')
        print('起点位形', start, ' FK z %.1f mm' % (K.fk(start)[2] * 1000))
        measured = []
        for x, y in pts:
            zc = touch_point(ch, x, y, args.z_start, args.z_min, args.pitch)
            if zc is not None:
                measured.append((x, y, zc))
        # 回起点
        move_to(ch, {k: int(start[k]) for k in ('2', '3', '4', '5', '6')}, chunk=20, sink=None)

    if len(measured) < 3:
        raise SystemExit(f'只测到 {len(measured)} 个点，至少需要 3 个才能拟合平面')

    # 先看一致性：真实桌面在 10 cm 范围内不应该差 5 mm 以上
    zs = [z for _, _, z in measured]
    if max(zs) - min(zs) > 0.008:
        raise SystemExit(f'!! 各点接触高度差 {(max(zs)-min(zs))*1000:.1f} mm（>8 mm），说明测量不可信：'
                         f'{ [round(z*1000,1) for z in zs] }\n   不写文件。原因通常是舵机跟不上'
                         f'或桌面不平，请检查后重测')
    A = np.array([[x, y, 1.0] for x, y, _ in measured])
    b = np.array(zs)
    coef, *_ = np.linalg.lstsq(A, b, rcond=None)
    resid = A @ coef - b
    out = {'a': float(coef[0]), 'b': float(coef[1]), 'c': float(coef[2]),
           'margin_m': 0.004,
           'fit_residual_mm': [round(float(r * 1000), 1) for r in resid],
           'points': [[round(x, 3), round(y, 3), round(z * 1000, 1)] for x, y, z in measured],
           'at': time.strftime('%Y-%m-%d %H:%M:%S')}
    tilt = float(np.degrees(np.arctan(np.hypot(coef[0], coef[1]))))
    if tilt > 4.0:
        raise SystemExit(f'!! 拟合出 {tilt:.1f}° 倾角（>4°），底座/桌面不可能这样，'
                         f'测量不可信，不写文件')
    out['tilt_deg'] = round(tilt, 2)
    OUT.write_text(json.dumps(out, indent=1))
    print(f'\n平面 z = {coef[0]:+.3f} x {coef[1]:+.3f} y {coef[2]*1000:+.1f} mm')
    print('残差(mm):', out['fit_residual_mm'])
    print(f'写入 {OUT}')


if __name__ == '__main__':
    main()
