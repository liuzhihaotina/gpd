#!/usr/bin/env python3
"""Put a held object down at a region of the table, by the calibration law (no learning).

The law (data/calib_reach/law.json) maps a point (u, v) of the HOME wrist image to the
grasp point (x, y) on the table and the wrist pitch; grasping uses it, placing reuses it.
Regions are the 9 cells of the calibrated range in the HOME image (上 = far from the base,
下 = near, 左/右 = image left/right), the same grid collect_expert.py shows:

    左上  上  右上
    左    中  右
    左下  下  右下

Motion: rise to the transit height -> straight line at that height to above the target
-> descend in steps to the release height (apply_to: stops when the object touches the
table, never pushes) -> open -> rise. ID2 is kept (the object stays as held).

Release height: the grasp-point height at which the object was gripped (it rested on the
table then), so it is set down the way it was picked up. Unknown -> law z_align (27 mm
block on the table) and the descent stops when blocked.

Library: place_at(ch, rec, target, z_grip=None, open_to=180)
CLI (arm already holding an object, anywhere):
    python3 scripts/place.py --region 左下
    python3 scripts/place.py --uv 200,300 --z-grip 0.035
    python3 scripts/place.py --region 中 --dry-run      # print the plan, no motion
Only the servo pulse range 0..1000 is checked (the operator watches the arm).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import arm_kinematics as K                               # noqa: E402
import expert_any as E                                   # noqa: E402
from run_recorded_sequence import read_axes              # noqa: E402

REGIONS = {'左上': (0, 0), '上': (1, 0), '右上': (2, 0),
           '左': (0, 1), '中': (1, 1), '右': (2, 1),
           '左下': (0, 2), '下': (1, 2), '右下': (2, 2)}
TRANSIT_DZ = 0.060       # carry the object this far above the release height
STEPS_DOWN = (0.030, 0.020, 0.010, 0.0)
RISE_DZ = 0.060


def region_uv(law, name):
    if name not in REGIONS:
        raise SystemExit(f'不认识区域 {name!r}，可选：{" ".join(REGIONS)}')
    i, j = REGIONS[name]
    (u0, u1), (v0, v1) = law['u_range'], law['v_range']
    du, dv = (u1 - u0) / 3, (v1 - v0) / 3
    return u0 + du * (i + 0.5), v0 + dv * (j + 0.5)


def target_point(law, u, v):
    """(x, y, pitch) of the grasp point for image point (u, v), as for a grasp."""
    def ev(entry):
        q = entry.get('coef_quad_1_u_v_uu_uv_vv')
        if q:
            return q[0] + q[1] * u + q[2] * v + q[3] * u * u + q[4] * u * v + q[5] * v * v
        c = entry['coef_1_u_v']
        return c[0] + c[1] * u + c[2] * v
    x, y = ev(law['x']), ev(law['y'])
    pc = law['pitch']['coef_1_reach']
    return x, y, pc[0] + pc[1] * (x * x + y * y) ** 0.5


def in_range(pose):
    return pose is not None and all(0 <= v <= 1000 for v in pose.values())


def ik_flex(x, y, z, pitch, window=30, step=2.5):
    """IK at ``pitch``; if that is unreachable or out of 0..1000, the nearest pitch within
    +/- ``window`` deg that is. A near-vertical grip (pitch ~170) at short reach cannot rise
    at constant pitch: ID3 goes below 0 within 30 mm (episode 20261102_234206)."""
    for k in range(int(window / step) + 1):
        for sgn in ((1,) if k == 0 else (-1, 1)):
            pose = K.ik(x, y, z, pitch + sgn * k * step)
            if in_range(pose):
                return pose, pitch + sgn * k * step
    return None, None


def plan(start_axes, x, y, pitch, z_rel, n_line=8):
    """Waypoints (axes 3-6): rise at start, straight line at transit height, descent."""
    sx, sy, sz, _, spt = K.fk(start_axes)
    z_tr = max(sz, z_rel + TRANSIT_DZ)
    pts = []
    if z_tr > sz + 0.003:
        for i in range(1, 4):                                   # rise in 3 steps
            pts.append(('上升', sx, sy, sz + (z_tr - sz) * i / 3, spt))
    for i in range(1, n_line + 1):
        f = i / n_line
        pts.append(('平移', sx + (x - sx) * f, sy + (y - sy) * f, z_tr, spt + (pitch - spt) * f))
    for dz in STEPS_DOWN:
        pts.append((f'下降 +{dz * 1000:.0f}mm', x, y, z_rel + dz, pitch))
    wps, last_pt = [], spt
    for name, px, py, pz, ppt in pts:
        # keep the pitch the previous point ended up with when the planned one is out of reach
        wp, used = ik_flex(px, py, pz, ppt)
        if wp is None:
            wp, used = ik_flex(px, py, pz, last_pt)
        if wp is None:
            raise E.Abort(f'放置路径上「{name}」这一点够不到（x={px * 1000:.0f} y={py * 1000:.0f} z={pz * 1000:.0f} mm）')
        wps.append((name, wp)); last_pt = used
    return wps


def place_at(ch, rec, target, z_grip=None, open_to=180, law=None):
    """``target``: region name or (u, v). Leaves the arm open, risen above the object."""
    law = law or json.loads(E.LAW.read_text())
    u, v = region_uv(law, target) if isinstance(target, str) else target
    x, y, pitch = target_point(law, u, v)
    z_rel = z_grip if z_grip is not None else law['z_align']
    a = read_axes(ch)[0]
    if a is None:
        raise E.Abort('读不到位形')
    id2 = int(a['2'])
    wps = plan(a, x, y, pitch, z_rel)
    print(f'放置到 {target}（u={u:.0f} v={v:.0f}）：x={x * 1000:.0f} y={y * 1000:.0f} mm  朝向 {pitch:.0f}°  '
          f'松爪高度 {z_rel * 1000:.0f} mm', flush=True)
    for name, wp in wps:
        got = E.apply_to(ch, rec, {**wp, '2': id2}, rounds=4, label=f'放置 {name}')
        if got is None:
            raise E.Abort(f'放置「{name}」后读不到位形，停在原地')
        if name.startswith('下降') and not all(abs(int(got[k]) - int(wp[k])) <= 15 for k in ('3', '4', '5', '6')):
            print(f'  {name}：物体已碰到桌面（被挡住），在这里松爪', flush=True)
            break
    gx, gy, gz, _, _ = K.fk(read_axes(ch)[0])
    print(f'  松爪处 x={gx * 1000:.0f} y={gy * 1000:.0f} z={gz * 1000:.0f} mm', flush=True)
    if E.open_wide(ch, open_to) is None:
        raise E.Abort('松爪没到位，停在原地')
    up, _ = ik_flex(gx, gy, gz + RISE_DZ, pitch)
    if up:
        E.apply_to(ch, rec, up, rounds=6)
    print('  已松爪并升起', flush=True)
    return {'region': target if isinstance(target, str) else None, 'u': u, 'v': v,
            'x': x, 'y': y, 'z_release': gz}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--region', help=' '.join(REGIONS))
    g.add_argument('--uv', help='HOME image point, e.g. 200,300')
    ap.add_argument('--z-grip', type=float, help='grasp-point height (m) at which the object was gripped')
    ap.add_argument('--open-to', type=int, default=180)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--home', action='store_true', help='go HOME afterwards (reset_after_grasp.sh)')
    args = ap.parse_args()
    law = json.loads(E.LAW.read_text())
    target = args.region or tuple(float(t) for t in args.uv.split(','))
    from step_client import StepChannel
    with StepChannel() as ch:
        if args.dry_run:
            a = read_axes(ch)[0]
            u, v = region_uv(law, target) if isinstance(target, str) else target
            x, y, pitch = target_point(law, u, v)
            for name, wp in plan(a, x, y, pitch, args.z_grip if args.z_grip is not None else law['z_align']):
                print(f'{name:10s} {wp}')
            return
        place_at(ch, None, target, args.z_grip, args.open_to, law)
    if args.home:
        import subprocess
        subprocess.run(['bash', str(E.RESET)])


if __name__ == '__main__':
    main()
