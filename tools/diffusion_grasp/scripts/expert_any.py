#!/usr/bin/env python3
"""Probe expert for objects other than the 30 mm red block.

Same method as pure_vision_grasp/scripts/probe_grasp.py (lateral law, constant
reach, descend-and-close probes), with the object found by OWLv2 (probe_any.py)
and three block-specific constants replaced. The changes come from the
2026-11-01 runs data/expert_runs/20261101_082510 (orange) and _082744 (big block):

1. Jaws open wide (ID1 180; server bound 175, table 160 = fully open) before the approach. probe_grasp
   opened to 300, sized for the block; the orange did not fit between the fingers.
2. Approach height is a fixed hover (ID5 460), not 519 - 0.730*w. That formula
   reads a larger object as closer and sent the open fingers onto the orange (ID5 420).
   The probes then descend 25 pulse at a time, so start depth no longer matters.
   460 is the block's own approach depth: at ID5 520 (run 20261101_085008) the
   camera pitched forward with the wrist and the orange left the frame.
3. Closing steps ID1 by 50 pulse with single ``open`` commands and stops when a step
   advances < 10, then re-targets ID1 to contact + 24. Not the server's ``grab``: it
   waits for +-6 on every step, ID1 always stops 12-15 short, so each step ran into its
   2.6 s timeout and the client gave up (no_reply, run 20261101_091157). probe_grasp commanded 530 at once:
   24 past contact on the block (506) but 113 past on the orange (417), a much harder
   squeeze; contact + 24 gives every object the block's squeeze.
   ID1 stops 12-15 pulse short of each target (test_gripper_open.py, 2026-11-01), so a
   step of S advances only ~S-15: with 30-pulse steps, 12 steps would end near 375 and
   an empty close would read as gripped. 50-pulse steps advance ~35 and reach the
   mechanical stop (~514-520), which reads as empty.
5. The first close is at --close-from (ID5 440), reached with the jaws open, not at the
   460 hover: closing at 460 caught the top of the orange (run 20261101_091157).
   The red block was gripped at ID5 420-443 in every probe run.
4. The jaws are opened in steps of at most 50 pulse. A single 314 -> 180 command did
   not move them (run 20261101_085008); stepped commands reached 195 for a 180 target.

Approach (default, when data/calib_reach/law.json exists; --no-law for the old constants):
the grasp point (x, y) comes from the object's HOME pixel (u, v) through the law fitted
by calib_reach.py on hand alignments, the wrist pitch from the operator's own
pitch-vs-reach habit, and arm_kinematics.ik turns it into servos. The arm moves along
straight Cartesian waypoints (HOME -> 25 mm above the closing height -> closing height),
every waypoint checked against the envelope and the table, then probes descend 8 mm at
a time, at most 24 mm. Leave-one-out on the 10 alignment pairs of 2026-11-01: predicted
closing point within 6 mm (median) / 20 mm (max) of the operator's.

Old constants (--no-law): ID6 = 710 - 0.590*u, ID3 = 273, ID4 = 856, gripped when ID1 <= 509,
depth floor ID5 405. The ID3 constant only holds for objects at the usual forward
distance (HOME image row v 239-345); farther objects need the reach calibration.
The w <= 150 start gate of probe_grasp is replaced by a pose check (at HOME), so
larger objects are not refused.

Usage:
    python3 scripts/expert_any.py --prompt "an orange" --dry-run
    python3 scripts/expert_any.py --prompt "an orange" --lift 40
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from detect_client import make_detector                        # noqa: E402
from probe_any import DetectorChannel                          # noqa: E402
from run_recorded_sequence import ENVELOPE, move_to, read_axes  # noqa: E402
import arm_kinematics as K                                     # noqa: E402

OUT = ROOT / 'data/expert_runs'
LAW = ROOT / 'data/calib_reach/law.json'
HOVER_DZ = 0.025      # hover this far above the closing height
PROBE_DZ = 0.008      # each empty probe descends this far
PROBE_DEPTH = 0.024   # deepest probe below the closing height
SETTLE_TOL = 0.005    # accept the grasp point within 5 mm of the target
SETTLE_MAX = 0.025    # never aim more than 25 mm past the target
CLOSE_TO = 530
GRIPPED_MAX = 509
GRAB_STEP = 50
HOLD_PAST_CONTACT = 24   # block: contact 506, target 530
OPEN_STEP = 50
DESCENT = 25


def lateral_and_reach(u0):
    """probe_grasp.targets_from without the w-based depth."""
    return {'3': 273, '4': 856, '6': round(710 - 0.590 * u0)}


def reply_id1(channel, reply):
    """ID1 from an open/close reply; if the bus dropped it, re-read with read_axes'
    silence retries (run 20261101_111633: one reply came back without ID1 at 386,
    the re-read gave 392 and the close could have gone on)."""
    got = (reply.get('after') or {}).get('1')
    if got is None:
        axes, _ = read_axes(channel)
        got = None if axes is None else int(axes['1'])
    return got


def open_wide(channel, target):
    """Open in steps of <= OPEN_STEP; return the read-back ID1, None if it stalls."""
    now = channel.call({'cmd': 'state'})['axes']['1']
    for _ in range(10):
        if now <= target + 30:
            return now
        step_to = max(target, now - OPEN_STEP)
        reply = channel.call({'cmd': 'open', 'to': step_to, 'tolerance': 16})
        got = reply_id1(channel, reply)
        if got is None:
            return None
        if got >= now - 5:          # no progress: retry once at the same target
            got = reply_id1(channel, channel.call({'cmd': 'open', 'to': step_to, 'tolerance': 16}))
            if got is None or got >= now - 5:
                return None
        now = got
    return now if now <= target + 30 else None


class Abort(Exception):
    """An episode stopped for a reason the operator should read; main() exits with it."""


def law_poses(law, u0, v0, z_offsets, features=None):
    """Grasp point from the calibration law, then IK for each height offset.
    Returns (point, pitch, [(dz, pose)]) or raises SystemExit with the reason."""
    v = v0
    if features and features.get('y_bot', 0) > 395 and features.get('w'):
        # box clipped by the bottom edge: the true center is farther (larger v), but
        # extrapolating beyond the calibration range (v <= 353 for 38 pairs) gives large
        # errors. Clamp the correction to stay within the range.
        v_max = law['v_range'][1]
        v_corrected = min(features['y_top'] + features['w'] * 0.6, v_max)
        print(f'  检测框被底边截断（y_bot={features["y_bot"]}），v 修正 {v0:.0f} → {v_corrected:.0f}（限标定范围 ≤{v_max:.0f}）', flush=True)
        v = v_corrected

    def evaluate(entry):
        q = entry.get('coef_quad_1_u_v_uu_uv_vv')
        if q:
            return q[0] + q[1] * u0 + q[2] * v + q[3] * u0 * u0 + q[4] * u0 * v + q[5] * v * v
        c = entry['coef_1_u_v']
        return c[0] + c[1] * u0 + c[2] * v
    x, y = evaluate(law['x']), evaluate(law['y'])
    # near-position offset removed after collecting pairs at v=350-383 (2026-11-02)
    pc = law['pitch']['coef_1_reach']
    pitch = pc[0] + pc[1] * (x * x + y * y) ** 0.5
    out = []
    for dz in z_offsets:
        pose = K.ik(x, y, law['z_align'] + dz, pitch)
        if pose is None:
            raise Abort(f'够不到：目标点 x={x*1000:.0f} y={y*1000:.0f} mm 高度 {(law["z_align"]+dz)*1000:.0f} mm 超出臂展')
        for k, val in pose.items():
            lo, hi = ENVELOPE[k]
            if not lo <= val <= hi:
                raise Abort(f'目标位形 ID{k}={val} 超出包络 {lo}-{hi}（高度偏移 {dz*1000:+.0f} mm），停止')
        if not K.table_ok(pose):
            raise Abort(f'目标位形 {pose} 算出指尖低于桌面，停止')
        out.append((dz, pose))
    return (x, y), pitch, out


def cartesian_path(start_axes, end_pose, steps=6):
    """Waypoints on a straight line (and linearly varying pitch) from start to end,
    so the joint moves cannot swing the gripper through the table in between."""
    x0, y0, z0, _, p0 = K.fk(start_axes)
    x1, y1, z1, _, p1 = K.fk(end_pose)
    # HOME itself is outside the envelope on ID3 (113 < 145), so allow each axis the
    # range between its start/end values and the envelope, never further out than those.
    bounds = {k: (min(ENVELOPE[k][0], int(start_axes[k]), int(end_pose[k])),
                  max(ENVELOPE[k][1], int(start_axes[k]), int(end_pose[k])))
              for k in ('3', '4', '5', '6')}
    path = []
    for i in range(1, steps + 1):
        t = i / steps
        pose = K.ik(x0 + t * (x1 - x0), y0 + t * (y1 - y0), z0 + t * (z1 - z0), p0 + t * (p1 - p0))
        if pose is None or not K.table_ok(pose) or any(not bounds[k][0] <= v <= bounds[k][1] for k, v in pose.items()):
            return None
        path.append(pose)
    path[-1] = dict(end_pose)
    return path


def in_envelope(pose):
    return all(ENVELOPE[k][0] <= v <= ENVELOPE[k][1] for k, v in pose.items())


def settle_to(channel, target, log=None, label='', max_past=SETTLE_MAX):
    """Put the grasp point at target = (x, y, z, pitch) despite the servo deadband.

    move_to leaves every axis inside its tolerance (ID3 8, ID4 12, ID5 15 pulse) but
    short of the target, and the shortfalls add up: run 20261101_112343 planned the
    first close at z 36 mm and stopped at z 51 mm (ID3 -7, ID4 -11, ID5 +12), so the
    block was gripped near its top. Here the actual grasp point is computed from the
    read-back pose and the next command aims past the target by the remaining error,
    so the axes move again, up to 3 corrections and SETTLE_MAX in total."""
    x, y, z, pitch = target
    cmd = [x, y, z]
    axes, err = None, None
    for attempt in range(4):
        pose = K.ik(cmd[0], cmd[1], cmd[2], pitch)
        if pose is None or not in_envelope(pose) or not K.table_ok(pose):
            print(f'  {label}补偿命令不可行（超臂展/包络/低于桌面），停在当前位置', flush=True)
            break
        move_to(channel, {int(k): v for k, v in pose.items()}, chunk=15, sink=None, tolerance=8)
        axes = read_axes(channel)[0]
        if axes is None:
            break
        got = K.fk(axes)[:3]
        err = [g - t for g, t in zip(got, (x, y, z))]
        if max(abs(e) for e in err) <= SETTLE_TOL:
            break
        cmd = [min(t + max_past, max(t - max_past, c - e)) for c, e, t in zip(cmd, err, (x, y, z))]
    if err is not None:
        print(f'  {label}到位误差 x{err[0]*1000:+.0f} y{err[1]*1000:+.0f} z{err[2]*1000:+.0f} mm（{attempt + 1} 次命令）', flush=True)
        if log:
            log.write(json.dumps({'settle': label, 'target_mm': [round(t * 1000) for t in (x, y, z)],
                                  'err_mm': [round(e * 1000, 1) for e in err], 'commands': attempt + 1,
                                  'axes': axes}) + '\n'); log.flush()
    return axes


RESET = Path('/ws/tools/pure_vision_grasp/data/抓取红木块序列集合/位置1/reset_after_grasp.sh')
def object_angle_image(contour_uv, frame_wh=(640, 400)):
    """Angle of the object's outline in the HOME image, folded into (-45, 45] deg, and its
    aspect ratio, from the SAM contour (cv2.minAreaRect in pixels). Positive = turned
    clockwise on screen, the convention of probe_grasp.estimate_block_angle
    (ID2 = 500 + 380*theta/90 for a block near the centre, verified 2026-10-31).
    Measured in the image on purpose: through the kinematic table frame the 27 mm block
    came out 40-54 mm wide and its angle followed the base yaw (2026-11-01), so that
    frame is not trusted for angles. calib_reach.py fits ID2 against this angle and u, v.
    Near positions: the box is clipped by the frame bottom (y_bot=399), so contour points
    on the frame edge (y >= H-4, x <= 3, x >= W-4) are discarded before fitting the
    rectangle to avoid biasing the angle to 0. If too few points remain, return None (2026-11-02)."""
    import cv2
    import numpy as np
    W, H = frame_wh
    pts = np.float32(contour_uv).reshape(-1, 2)
    # mostly outside the frame (near positions, 2026-11-02 pairs 044356/050936: only a corner
    # or a thin strip visible at the bottom edge): no method recovers the angle, say so
    touches = pts[:, 1].max() >= H - 4
    vis_h, vis_w = np.ptp(pts[:, 1]), np.ptp(pts[:, 0])
    if touches and vis_h < 0.8 * vis_w:
        return None, None
    # drop points on the frame edge (clipped boxes: bottom y ~ H-1, sometimes left/right x ~ 0 or W-1)
    keep = (pts[:, 0] > 3) & (pts[:, 0] < W - 4) & (pts[:, 1] < H - 4)
    pts_trim = pts[keep]
    if len(pts_trim) < 20:
        return None, None       # too few points: the box is severely clipped, angle unreliable
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts_trim)
    theta = (ang + 45.0) % 90.0 - 45.0
    return round(float(theta), 1), round(float(max(w, h) / max(1e-6, min(w, h))), 2)


def id2_from_law(law, theta, u, v):
    """ID2 from the wrist law fitted by calib_reach.py, or None if there is none yet."""
    w = law.get('id2') or {}
    c = w.get('coef_1_theta_u_v')
    if not c:
        return None
    raw = c[0] + c[1] * theta + c[2] * u + c[3] * v
    q = w.get('quarter_pulse', 375.0)
    lo, hi = ENVELOPE['2']
    # a square object looks the same every 90 deg: take the equivalent turn closest to 500
    options = [raw + q * k for k in range(-3, 4) if lo <= raw + q * k <= hi]
    if not options:
        return None
    return int(round(min(options, key=lambda x: abs(x - 500))))



CLEAR_DZ = (0.060, 0.040, 0.025)   # after releasing, rise this far above the closing height (first reachable)
LIFT_HELD_RATIO = 0.85            # held if the object's width after the lift is >= this x its width before the close


def apply_to(ch, rec, pose, rounds=3, tol=None, label=''):
    """Drive axes 2-6 to ``pose`` with the server's ``apply`` (one publish per call,
    deltas clamped to 60). Unlike move_to it never enlarges a request when an axis does
    not move, so a held object that meets the table is not pushed into it: each round
    asks only for the remaining difference to the target, never past it."""
    tol = tol or {'2': 6, '3': 6, '4': 10, '5': 12, '6': 6}
    for r in range(rounds):
        axes, _ = read_axes(ch)
        if axes is None:
            if label and rec and hasattr(rec, 'log'): rec.log({'apply_to': label, 'target': pose, 'got': None, 'blocked': False, 'round': r})
            return None
        deltas = {k: int(pose[k]) - int(axes[k]) for k in pose if k in tol and abs(int(pose[k]) - int(axes[k])) > tol[k]}
        if not deltas:
            if label and rec and hasattr(rec, 'log'): rec.log({'apply_to': label, 'target': pose, 'got': axes, 'blocked': False, 'round': r})
            return axes
        before = dict(axes)
        ch.call({'cmd': 'apply', 'deltas': deltas, 'tolerance': 6})
        after, _ = read_axes(ch)
        if after is None or all(abs(int(after[k]) - int(before[k])) < 3 for k in deltas):
            if label and rec and hasattr(rec, 'log'): rec.log({'apply_to': label, 'target': pose, 'got': after, 'blocked': True, 'round': r})
            return after           # blocked (e.g. the object rests on the table): stop, do not push
    final = read_axes(ch)[0]
    if label and rec and hasattr(rec, 'log'): rec.log({'apply_to': label, 'target': pose, 'got': final, 'blocked': False, 'round': rounds})
    return final


def place_back(ch, rec, grasp_axes, target, open_to, gripped):
    """Release the object where it was taken, then rise clear of it.

    reset_after_grasp.sh opens the jaws wherever the arm is, so after a lift the
    object fell (2026-11-01, the operator caught it). Here: back to the exact pose of
    the close (the object was resting on the table there), with apply_to so nothing
    is pushed further if the object touches down early; open; rise vertically to the
    highest reachable of CLEAR_DZ above the closing height. Going HOME from there in
    one command (run_episode, after the channel is closed) never dips below the start
    height (checked on all 38 calibration positions)."""
    x, y, z_close, pitch = target
    if gripped:
        # stepwise descent (3 waypoints) to slow down and soften the landing
        print('放回：分三段回到夹取时的位形（不越过、不加力）', flush=True)
        for i, dz in enumerate((0.020, 0.010, 0.0), 1):
            wp = K.ik(x, y, z_close + dz, pitch)
            if not (wp and in_envelope(wp) and K.table_ok(wp)):
                continue               # this intermediate waypoint is unreachable: try the next one
            got = apply_to(ch, rec, wp, label=f'放回 {i}/3')
            if got and i == 3:
                print(f'  放回位置误差 z{(K.fk(got)[2] - K.fk(grasp_axes)[2]) * 1000:+.0f} mm', flush=True)
            if got is None or not all(abs(int(got[k]) - int(wp[k])) <= 15 for k in ('3', '4', '5', '6')):
                break                  # blocked or far from the waypoint: stop descending
    if open_wide(ch, open_to) is None:
        raise Abort('!! 放回后张不开夹爪，停在原地，请人工处理')
    for dz in CLEAR_DZ:
        up = K.ik(x, y, z_close + dz, pitch)
        if up and in_envelope(up) and K.table_ok(up):
            print(f'松爪后竖直升到闭爪高度 +{dz * 1000:.0f} mm', flush=True)
            got = apply_to(ch, rec, up, rounds=6)
            if got:
                print(f'  升到 z={K.fk(got)[2] * 1000:.0f} mm', flush=True)
            return
    raise Abort('!! 升起的位形都不可达，停在原地，请人工处理')


def close_probe(channel):
    """Close in GRAB_STEP steps; stop when a step advances < 10 (object or mechanical stop)."""
    now = channel.call({'cmd': 'state'})['axes']['1']
    trail = []
    for _ in range(14):
        target = min(CLOSE_TO, now + GRAB_STEP)
        reply = channel.call({'cmd': 'open', 'to': target, 'tolerance': 20})
        reread = (reply.get('after') or {}).get('1') is None
        got = reply_id1(channel, reply)
        trail.append({'target': target, 'id1': got, 'status': reply.get('status'), 'reread': reread})
        if got is None:
            return {'status': 'NO_READ', 'trail': trail}, None
        if got - now < 10 or got >= CLOSE_TO - 20:
            return {'status': 'STOPPED', 'trail': trail}, got
        now = got
    return {'status': 'STEPS_EXHAUSTED', 'trail': trail}, None


def ease_grip(channel, closed, hold):
    """Re-target ID1 to contact + hold so the squeeze matches the block's."""
    reply = channel.call({'cmd': 'open', 'to': min(CLOSE_TO, closed + hold), 'tolerance': hold + 16})
    return (reply.get('after') or {}).get('1')


class Recorder:
    """Snapshots at key poses in the format of the pure_vision_grasp collection
    (steps.jsonl rows of kind 'snapshot'), so build_dataset.py turns consecutive
    snapshots into training transitions: home -> hover -> closing height -> each
    probe -> after close -> after lift."""

    def __init__(self, run_dir, save_ext: bool = False):
        self.file = (run_dir / 'steps.jsonl').open('a')
        self.run_dir = run_dir
        self.save_ext = save_ext
        self.ext_fail = 0          # 外视角/深度没存上的快照数（采集结束提示用）

    def snap(self, ch, tag, f=None, axes=None):
        f = f or ch.call({'cmd': 'features'})
        if axes is None:
            axes, _ = read_axes(ch)
        if axes is None or ch.last_frame is None:
            return
        ext_name = None
        if self.save_ext:
            # 每个快照同时存 D435i 外视角 + 对齐深度（深度供计划 B 用；手动采集原来只有腕部图）
            stem = Path(ch.last_frame).stem
            out = self.run_dir / 'frames' / f'{stem}_ext.jpg'
            dep = self.run_dir / 'frames' / f'{stem}_depth.npz'
            env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '100'),
                       FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
            try:
                r = subprocess.run([sys.executable, str(Path(__file__).parent / 'ext_cam.py'),
                                    '--out', str(out), '--depth', str(dep)],
                                   capture_output=True, text=True, timeout=20, env=env)
                if r.returncode == 0 and out.exists():
                    ext_name = f'frames/{stem}_ext.jpg'
                else:
                    self.ext_fail += 1
            except Exception:                                     # noqa: BLE001
                self.ext_fail += 1
        row = {'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot', 'tag': tag, 'axes': axes,
               **{k: f.get(k) for k in ('u', 'v', 'y_top', 'w', 'du', 'dv', 'score', 'box')},
               'status': f.get('status'), 'image': f'frames/{ch.last_frame}'}
        if ext_name:
            # build_dataset 认的是 image_ext（它再写成 data/episodes 里的 frame_ext）
            row['image_ext'] = ext_name
        self.file.write(json.dumps(row, ensure_ascii=False) + '\n'); self.file.flush()

    def close(self):
        self.file.close()


class _NoRecord:
    def snap(self, *a, **k):
        pass

    def close(self):
        pass


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--prompt', required=True)
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--open-to', type=int, default=180)
    ap.add_argument('--hover-id5', type=int, default=460)
    ap.add_argument('--close-from', type=int, default=440, help='ID5 of the first close, reached with jaws open')
    ap.add_argument('--probes', type=int, default=6)
    ap.add_argument('--min-id5', type=int, default=405)
    ap.add_argument('--id2', default='auto',
                    help="wrist roll at the hover: 'auto' = wrist law from calib_reach (object angle + position; "
                         "500 until that law exists), 'none' = 500, or a pulse value")
    ap.add_argument('--lift', type=int, default=0,
                    help='after a grip, lift to check the object comes along: mm straight up with the law, '
                         'ID3 pulses with --no-law')
    ap.add_argument('--hold', type=int, default=HOLD_PAST_CONTACT,
                    help='servo target past the contact point while holding (squeeze); raise if the object slips')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--keep', action='store_true',
                    help='keep holding the object at the end instead of putting it back and returning HOME')
    ap.add_argument('--no-law', action='store_true', help='use the old constants (ID3 273, ID4 856, ID6 law) instead of data/calib_reach/law.json')
    ap.add_argument('--allow-extrapolate', action='store_true', help='run even if the object is outside the calibrated u/v range')
    args = ap.parse_args(argv)
    if not 175 <= args.open_to <= 300:
        sys.exit('--open-to must be within 175-300')
    return args


def run_episode(args, detector, run_dir, record=False, takeover=None):
    """One grasp attempt. Returns {'gripped': bool, ...}; raises Abort with the reason
    when it stops early (nothing reachable, object not visible, bus silent...).

    ``takeover(ch, rec, reason) -> result``: called instead of raising, with the channel
    still open and the arm where the expert stopped, so the operator can finish the
    episode by hand (collect_expert). Probes exhausted also goes there instead of the
    automatic put-back."""
    (run_dir / 'frames').mkdir(parents=True, exist_ok=True)
    (run_dir / 'args.json').write_text(json.dumps({**vars(args), 'script': 'expert_any.py'}, ensure_ascii=False))
    log = (run_dir / 'probes.jsonl').open('a')
    rec = Recorder(run_dir) if record else _NoRecord()
    try:
        with DetectorChannel(detector, args.prompt, run_dir) as ch:
            try:
                result = _episode(args, ch, log, rec, takeover is not None)
            except Abort as exc:
                if takeover is None:
                    raise
                result = takeover(ch, rec, str(exc))
    finally:
        log.close(); rec.close()
    if result.get('released'):
        # one command to HOME (all servos, <= 2 s) like the operator does; the jaws are
        # empty and clear of the object. Run after the channel is closed: both publish.
        print('回 HOME（reset_after_grasp.sh：一条命令，带读回确认）', flush=True)
        rc = subprocess.run(['bash', str(RESET)]).returncode
        result['returned_home'] = rc == 0
    (run_dir / 'result.json').write_text(json.dumps(result))
    if result.get('released') and not result['returned_home']:
        raise Abort('!! 回 HOME 的读回校验没通过，请人工确认机械臂位置')
    return result


def _episode(args, ch, log, rec, hand_over=False):
    f = ch.call({'cmd': 'features'})
    axes, why = read_axes(ch)
    if axes is None:
        raise Abort(f'bus_silent: {why}')
    if f.get('u') is None:
        raise Abort(f'看不到 {args.prompt!r}')
    # 起点闸门：横向公式与 ID3 常数都是从 HOME 起步标定的
    if int(axes['3']) > 130 or int(axes['5']) < 560:
        raise Abort(f'起点不在 HOME（ID3={axes["3"]} 应≤130，ID5={axes["5"]} 应≥560），先回 HOME 再跑')
    rec.snap(ch, 'home', f)
    print(f'起点 u={f["u"]} v={f["v"]} w={f["w"]}  位形 {axes}')
    use_law = LAW.exists() and not args.no_law
    id2_target, id2_note = 500, 'none'
    if str(args.id2).lstrip('-').isdigit():
        id2_target, id2_note = int(args.id2), 'given'
    elif args.id2 == 'auto' and use_law:
        theta = None
        try:
            from PIL import Image
            seg = ch.detector.segment(Image.open(ch.run_dir / 'frames' / ch.last_frame), f['box'])
            if seg.get('contour'):
                theta, aspect = object_angle_image(seg['contour'])
        except Exception as exc:
            print(f'  物体朝向估计失败（{exc}），ID2 保持 500')
        law_id2 = id2_from_law(json.loads(LAW.read_text()), theta, f['u'], f['v']) if theta is not None else None
        if theta is None:
            id2_note = '物体轮廓被画面边缘截断太多，测不出朝向，ID2 保持 500'
        elif law_id2 is None:
            id2_note = f'图像朝向 {theta}°，还没有 ID2 标定公式，保持 500'
        else:
            id2_target, id2_note = law_id2, f'图像朝向 {theta}° → ID2 {law_id2}'
    print(f'  ID2：{id2_note}')
    lo2, hi2 = ENVELOPE['2']
    if not lo2 <= id2_target <= hi2:
        raise Abort(f'ID2={id2_target} 超出包络 {lo2}-{hi2}')
    ladder = []
    if use_law:
        law = json.loads(LAW.read_text())
        (ur, vr) = law['u_range'], law['v_range']
        # no margin: run 20261102_140807 (v 58.6, calibrated 74-383, then 20 px margin) went
        # outside the fitted range and pressed the gripper into the table
        outside = not (ur[0] <= f['u'] <= ur[1] and vr[0] <= f['v'] <= vr[1])
        if outside and not args.allow_extrapolate:
            raise Abort(f'物体在标定范围外（u {ur[0]:.0f}–{ur[1]:.0f}，v {vr[0]:.0f}–{vr[1]:.0f}，现在 u={f["u"]:.0f} v={f["v"]:.0f}），停止；'
                        f'把物体挪进范围再跑')
        # the box touches the top/left/right frame edge: part of the object is outside the
        # view and the box centre is wrong (140807: y_top 0). The bottom edge is handled by
        # the clipped-box correction in law_poses.
        box = f.get('box') or [0, 0, 0, 0]
        if box[1] <= 2 or box[0] <= 2 or box[2] >= 637:
            raise Abort(f'物体在画面边缘露不全（检测框 {box}），位置不可信，停止；把物体挪到画面内再跑')
        # probes go down PROBE_DZ at a time, at most PROBE_DEPTH, never below the table floor
        n_probe = 1 + sum(1 for i in range(1, int(round(PROBE_DEPTH / PROBE_DZ)) + 1)
                          if law['z_align'] - PROBE_DZ * i >= K.TABLE_Z_MIN)
        offsets = [HOVER_DZ] + [-PROBE_DZ * i for i in range(n_probe)]
        (tx, ty), pitch, poses = law_poses(law, f['u'], f['v'], offsets, features=f)
        goal, ladder = poses[0][1], [pose for _, pose in poses[1:]]
        targets = [(tx, ty, law['z_align'] + dz, pitch) for dz, _ in poses]   # hover, then probe heights
        print(f'标定公式：目标点 x={tx*1000:.0f} y={ty*1000:.0f} mm  朝向 {pitch:.0f}°  '
              f'闭爪高度 {law["z_align"]*1000:.0f} mm，探针 {n_probe} 次每次降 {PROBE_DZ*1000:.0f} mm')
        print('  悬停 ' + ' '.join(f'{k}={v}' for k, v in goal.items()) + '   第一次闭爪 '
              + ' '.join(f'{k}={v}' for k, v in ladder[0].items()), flush=True)
    else:
        goal = lateral_and_reach(f['u'])
        lo, hi = ENVELOPE['6']
        goal['6'] = max(lo, min(hi, goal['6']))
        goal['5'] = max(args.hover_id5, args.min_id5)
        print('常数模式对位目标（悬停）: ' + '  '.join(f'{k}={v}' for k, v in goal.items()), flush=True)
    if args.dry_run:
        print('(dry-run) 不动作')
        return {'gripped': False, 'dry_run': True}

    got = open_wide(ch, args.open_to)
    print(f'分步张爪到 {args.open_to} → ID1={got}', flush=True)
    if got is None:
        raise Abort(f'!! 张爪没到位（要 {args.open_to}），停止，不带着窄爪下去')
    if use_law:
        path = cartesian_path(axes, goal)
        if path is None:
            raise Abort('从 HOME 到悬停点的直线路径上有点超出臂展/包络/低于桌面，停止')
        for wp in path[:-1]:
            move_to(ch, {int(k): v for k, v in wp.items()}, chunk=20, sink=None, tolerance=8)
        settle_to(ch, targets[0], log, '悬停')
    else:
        move_to(ch, {int(k): v for k, v in goal.items()}, chunk=20, sink=None, tolerance=6)
    axes = read_axes(ch)[0]
    f = ch.call({'cmd': 'features'})
    print(f'悬停 3={axes["3"]} 4={axes["4"]} 5={axes["5"]} 6={axes["6"]}  u={f.get("u")} w={f.get("w")} '
          f'指尖 {"可见" if f.get("tips_ok") else "看不到"}', flush=True)
    if f.get('u') is None:
        raise Abort('悬停后看不到物体：不在夹爪下方，停止')
    rec.snap(ch, 'hover', f)
    if id2_target != 500:          # turn the wrist above the object, before descending
        move_to(ch, {'2': id2_target}, chunk=15, sink=None, tolerance=6)
        print(f'  悬停处转腕到 ID2={read_axes(ch)[0]["2"]}', flush=True)

    if use_law:
        down = cartesian_path(read_axes(ch)[0], ladder[0], steps=3)
        if down is None:
            raise Abort('从悬停点竖直下降的路径不可行，停止')
        for wp in down[:-1]:
            move_to(ch, {int(k): v for k, v in wp.items()}, chunk=15, sink=None, tolerance=8)
        settle_to(ch, targets[1], log, '闭爪高度')
        print(f'张着爪竖直下降到闭爪高度：{read_axes(ch)[0]}', flush=True)
    else:
        start5 = max(args.close_from, args.min_id5)
        if start5 < int(axes['5']):
            move_to(ch, {'5': start5}, chunk=DESCENT, sink=None, tolerance=6)
            print(f'张着爪下降到 ID5={read_axes(ch)[0]["5"]} 再开始闭爪', flush=True)
    f_close = ch.call({'cmd': 'features'})
    rec.snap(ch, 'probe1', f_close)
    for probe in range(1, args.probes + 1):
        reply, closed = close_probe(ch)
        axes = read_axes(ch)[0]
        gripped = closed is not None and closed <= GRIPPED_MAX
        row = {'probe': probe, 'id1': closed, 'grab_status': reply.get('status'),
               'trail': reply.get('trail'), 'axes': axes}
        log.write(json.dumps(row, ensure_ascii=False) + '\n'); log.flush()
        print(f'探针 {probe}: ID5={axes["5"]} 闭到 ID1={closed}（{reply.get("status")}）'
              + (' → 夹到' if gripped else ' → 空夹'), flush=True)
        if gripped:
            grasp_axes = dict(axes)
            held = ease_grip(ch, closed, args.hold)
            log.write(json.dumps({'probe': probe, 'eased_to': closed + args.hold, 'held_id1': held}) + '\n'); log.flush()
            print(f'  夹紧力回调：目标改为 {closed + args.hold}（接触 +{args.hold}），读回 {held}', flush=True)
            rec.snap(ch, 'after_close')
            if args.lift:
                up = None
                if use_law:
                    x, y, z, _, pt = K.fk(axes)
                    up = K.ik(x, y, z + args.lift / 1000.0, pt)
                if up:      # law mode: straight up by --lift mm
                    move_to(ch, {int(k): v for k, v in up.items()}, chunk=15, sink=None, tolerance=8)
                else:
                    move_to(ch, {'3': int(axes['3']) - args.lift}, chunk=15, sink=None, tolerance=6)
                f2 = ch.call({'cmd': 'features'})
                rec.snap(ch, 'after_lift', f2)
                # held: the object rises with the wrist camera and keeps its size; left on the
                # table it shrinks (run 20261101_145209: ID1 504 read as gripped, w 236 -> 179)
                w0, w1 = f_close.get('w'), f2.get('w')
                lift_held = None if not (w0 and w1) else w1 >= LIFT_HELD_RATIO * w0
                lift_check = {'w_before_close': w0, 'w_after_lift': w1, 'held': lift_held}
                print(f'抬升 {args.lift} 后：物体宽 {w0} → {w1} px  '
                      + {True: '跟着抬起来了', False: '变小了，留在桌上 → 没夹住', None: '检测不到，判断不了'}[lift_held], flush=True)
            else:
                lift_check = None
            held = not (lift_check and lift_check['held'] is False)
            print('结束：' + ('夹住了' if held else 'ID1 判夹到但抬升检查没通过，按没夹住处理'))
            result = {'gripped': held, 'id1': closed, 'probe': probe, 'lifted': bool(args.lift), 'lift_check': lift_check}
            if use_law and not args.keep:
                place_back(ch, rec, grasp_axes, targets[1], args.open_to, True)   # jaws closed: always go back down first
                result['released'] = True
            return result
        if closed is None:
            print('!! 闭爪结果读不到，停止'); break
        if open_wide(ch, args.open_to) is None:
            print('!! 空夹后张不开，停止'); break
        if use_law:
            if probe >= len(ladder):
                print('已到探针最深处，停止'); break
            settle_to(ch, targets[probe + 1], log, f'探针 {probe + 1} ')
            f_close = ch.call({'cmd': 'features'})
            rec.snap(ch, f'probe{probe + 1}', f_close)
            continue
        next5 = int(axes['5']) - DESCENT
        if next5 < args.min_id5:
            print(f'已到深度下限 ID5={axes["5"]}，停止'); break
        move_to(ch, {'5': next5}, chunk=DESCENT, sink=None, tolerance=6)
    print('探针用尽仍未夹到')
    if hand_over:
        raise Abort('探针用尽仍未夹到（爪子张开停在最后一次探针的高度）')
    result = {'gripped': False}
    if use_law and not args.keep:
        place_back(ch, rec, None, targets[1], args.open_to, False)
        result['released'] = True
    return result


def main():
    args = parse_args()
    run_dir = OUT / time.strftime('%Y%m%d_%H%M%S')
    print(f'记录在 {run_dir}')
    try:
        with make_detector(args.detector) as detector:
            result = run_episode(args, detector, run_dir)
    except Abort as exc:
        sys.exit(str(exc))
    return 0 if result.get('gripped') or result.get('dry_run') else 1


if __name__ == '__main__':
    raise SystemExit(main())
