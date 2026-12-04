#!/usr/bin/env python3
"""Run a v2 policy (models/v2_*) on the real arm, one supervised move at a time.

The arm first goes to HOME (the start pose of every training episode). Each step:
grab a wrist frame, predict the next H moves of ID1..ID6, and on Enter drive the
sum of the first --chunk moves (action chunking). ID1 is the gripper: +ve closes,
-ve opens. The arm axes go first with move_to, then ID1 with one 'open' command whose
read-back is printed: a close that stops well short of its target means the jaws are
on the object. That read-back is in the next step's pose input, so a model trained on
it can learn to stop closing.

Why chunks (2026-11-01 runs v2_072100 / v2_072233): the demos start in two styles
from the same home image (scripted: ID5 -93 alone; DAgger: mixed axes), so the
MSE-trained first move is an average of both and small. Below the deadband
move_to skips it, the image does not change, and the arm stalls. The 4-move sum
had the right size (ID3 +77, ID5 -68 at home). --chunk 1 gives the old behaviour.
Clamp: the 99th percentile of single training moves, per axis.

Closing by the model is shown before it runs; you can still close yourself with
``c``. A close is executed with the ``grab`` contact probe: open to the current ID1,
then step +50 toward ``--max-id1`` until the jaws stall (advance < 8 pulse). A single
``open`` jump is what v5 did on 2026-11-08 07:35/07:46 and it stopped at ID1 366/451,
while the same objects need 580-630 - those lifts were empty. After a close the script
lifts ID3 -30, re-reads ID1 (growth > 15 pulse = the object slipped) and asks whether
the object came up.

There is no depth floor and no depth gate: the contact depth depends on the object and on
where it sits, so ID5 is only clamped to the servo envelope (135..875, from
/ws/docs/舵机值变化参考.md) like every other axis. The model decides when to close. A close
that hits ``FREE`` (jaws closed on nothing) triggers a 40-pulse descent and another probe.

Keys: Enter = execute, a = execute all following moves without asking (still
stops to ask when the model wants to close), c = close now, q = stop.

Usage:
    python3 scripts/run_v2.py --model models/v2_all_20261101/model.pth
    python3 scripts/run_v2.py --model ... --dry-run     # predict only, arm does not move
"""
from __future__ import annotations

import argparse
import base64
import os
import io
import json
import math
import shutil
import socket
import sys
import time
from pathlib import Path

import numpy as np

# The openpi client opens the websocket with the default ping_interval=20 s. When the tunnel
# stalls (laptop sleep, weak wifi) the keepalive thread raises inside the library and the whole
# script dies with a traceback (2026-11-13 11:54). Disable keepalive; a dead socket then shows
# up as a timeout on the next infer(), which our retry handles.
try:                                                    # pragma: no cover
    import websockets.sync.client as _wsc

    _orig_connect = _wsc.connect

    def _connect_no_ping(uri, **kw):
        kw.setdefault('ping_interval', None)
        kw.setdefault('close_timeout', 2)
        return _orig_connect(uri, **kw)

    _wsc.connect = _connect_no_ping
except Exception:                                       # noqa: BLE001
    pass
from PIL import Image

REQUIRED_ARGS = (
    'chunk',
    'close_fix',
    'close_id5_offset',
    'close_mode',
    'close_retries',
    'close_rounds',
    'close_step',
    'contact_advance',
    'dagger',
    'depth_stall_abort',
    'dry_run',
    'empty_id1',
    'id3_step',
    'id5_step',
    'lift_mm',
    'lift_steps',
    'max_id1',
    'min_approach',
    'model',
    'no_home',
    'object',
    'path_fix',
    'place_back',
    'place_lower_mm',
    'policy',
    'prompt',
    'reopen_id1',
    'samples',
    'save_ext',
    'server',
    'servo',
    'servo_color',
    'servo_hsv',
    'servo_min_area',
    'servo_tol_u',
    'servo_tol_v',
    'servo_u',
    'servo_v',
    'skip_detect',
    'steps',
)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import arm_kinematics as K                                # noqa: E402
from policy_v2 import AXES, load, predict                 # noqa: E402
from run_recorded_sequence import ENVELOPE, ID1_RANGE, move_to, read_axes  # noqa: E402
from step_client import StepChannel                       # noqa: E402

OUT = ROOT / 'data/real_runs'
HOME = {'1': 300, '2': 500, '3': 113, '4': 830, '5': 595, '6': 500}   # pure_vision_grasp hil_cmd.HOME
CAP = {'1': 250, '2': 20, '3': 95, '4': 30, '5': 100, '6': 50}   # ~99th percentile of training moves; ID1: one full close
REMOTE_ORDER = ('2', '3', '4', '5', '6', '1')   # training order of the SLA dataset
ID5_LO, ID5_HI = ENVELOPE['5']                   # 135/875 per /ws/docs/舵机值变化参考.md


def grab(channel, path):
    for _ in range(2):
        reply = channel.call({'cmd': 'rgb', 'quality': 95})
        if reply.get('image_b64'):
            image = Image.open(io.BytesIO(base64.b64decode(reply['image_b64']))).convert('RGB')
            if path is not None:
                image.save(path)
            return image
        time.sleep(0.3)
    raise RuntimeError(f'no_frame: {reply.get("status")} {reply.get("reason")}')


class _Tee:
    """Write to the terminal and to a file, so the console lines survive the run."""

    def __init__(self, *streams):
        self.streams = streams

    def write(self, data):
        for s in self.streams:
            s.write(data)
        return len(data)

    def flush(self):
        for s in self.streams:
            s.flush()

    def isatty(self):
        return False


def open_remote(host, port, timeout_s=120.0):
    """Open the policy websocket and give the socket a timeout.

    With keepalive disabled a dead tunnel would block forever inside recv(); a socket timeout
    turns that into an exception our retry loop can handle.

    2026-11-25: this used to be 15 s. Real inferences take 17-30 s on the 5090 (more when the
    server is busy), so every slow step tripped the timeout and the run printed
    "推理连接中断" while the server had actually answered. 120 s only fires on a dead tunnel.
    """
    sys.path.insert(0, str(ROOT / '.pydeps'))
    sys.path.insert(0, str(ROOT / 'sla_integration'))
    from openpi_client.websocket_client_policy import WebsocketClientPolicy   # noqa: WPS433
    client = WebsocketClientPolicy(host, int(port))
    try:
        client._ws.socket.settimeout(timeout_s)
    except Exception:                                   # noqa: BLE001
        pass
    return client


EXT_TMP = Path('/tmp/dg_ext.jpg')


def grab_ext(path: Path | None = None, attempts: int = 2,
             depth_target: Path | None = None) -> Path | None:
    """One D435i frame via scripts/ext_cam.py, retried once.

    A miss used to leave a hole in the middle of an episode, which made to_lerobot fall back
    to the wrist view for the WHOLE episode (four such episodes on 2026-11-15). Two attempts
    cost nothing when the driver is healthy (<0.4 s each).
    """
    import subprocess
    out = Path(path or EXT_TMP)
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '100'),
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    for _ in range(max(1, attempts)):
        try:
            cmd = [sys.executable, str(HERE / 'ext_cam.py'), '--out', str(out)]
            if depth_target is not None:
                cmd += ['--depth', str(depth_target)]
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=20, env=env)
            if r.returncode == 0 and out.exists():
                return out
        except Exception:                               # noqa: BLE001
            pass
        time.sleep(0.1)
    return None


def tip_height_log(axes, obj_top_mm, tag=''):
    """Report where the fingertips are relative to the table. Logging only, never blocks."""
    try:
        import tip_height as _th
        fit = _th.load_fit()
        h = _th.predict(axes, fit)
        if h is None:
            print('    指尖高度：没有 data/tip_height_fit.json，跳过', flush=True)
            return None
        warn = ''
        dom = (fit or {}).get('domain') or {}
        for k in ('3', '4', '5'):
            lo, hi = dom.get(k, (None, None))
            if lo is not None and not (lo <= float(axes[k]) <= hi):
                warn += f' ID{k}={float(axes[k]):.0f}∉[{lo:.0f},{hi:.0f}]'
        target = None if obj_top_mm is None else obj_top_mm - 10.0
        tail = '' if target is None else f'，目标 ≤ {target:.1f} mm（差 {target - h:+.1f}）'
        flag = f'  ⚠ 外推：{warn}' if warn else ''
        ax = ' '.join(f'ID{k} {float(axes[k]):.0f}' for k in ('3', '4', '5'))
        print(f'    指尖高度{tag}：离桌面 {h:.1f} mm{tail}   [{ax}]{flag}', flush=True)
        return h
    except Exception as exc:                                  # noqa: BLE001
        print(f'    指尖高度记录失败（{exc}）', flush=True)
        return None


def ask(prompt):
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return 'q'


class DaggerLog:
    """Writes the session in data/collect format so build_dataset.py can ingest it.

    Every executed move stores one snapshot: the frame the policy saw *before* the move and
    the pose *after* it. build_dataset derives (state, action, next_state) from consecutive
    snapshots, so a human-taken step becomes a correction sample.
    """

    def __init__(self, root: Path, object_name: str, prompt: str, kind: str):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.dir = root / 'pending' / stamp
        (self.dir / 'frames').mkdir(parents=True)
        self.n = 0
        self.files = []
        (self.dir / 'meta.json').write_text(json.dumps({
            'schema': 'episode_v2', 'kind': kind, 'prompt': prompt, 'object': object_name,
            'background': 'plain', 'lighting': 'normal', 'started': stamp}, ensure_ascii=False, indent=1))
        self.log = (self.dir / 'steps.jsonl').open('a')

    def snap(self, frame_path: Path, axes: dict, tag: str, ext_path: Path | None = None,
             ext_reused: bool = False):
        name = f'{self.n:03d}{frame_path.suffix or ".jpg"}'
        shutil.copy(frame_path, self.dir / 'frames' / name)
        row = {'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot', 'tag': tag,
               'axes': {k: int(axes[k]) for k in AXES},
               'u': None, 'v': None, 'w': None, 'image': f'frames/{name}'}
        if ext_path is not None and Path(ext_path).exists():
            ext_name = f'{self.n:03d}_ext.jpg'
            shutil.copy(ext_path, self.dir / 'frames' / ext_name)
            row['image_ext'] = f'frames/{ext_name}'
            if ext_reused:
                row['image_ext_reused'] = True
        self.log.write(json.dumps(row) + '\n')
        self.log.flush()
        self.n += 1

    def finish(self, success: bool, id1_closed, moves: int):
        self.log.close()
        (self.dir / 'label.json').write_text(json.dumps({
            'success': bool(success), 'label_source': 'manual_operator',
            'id1_closed': id1_closed, 'moves': moves, 'placed': None,
            'background': 'plain', 'labeled_at': time.strftime('%Y-%m-%d %H:%M:%S')},
            ensure_ascii=False, indent=1))
        bucket = 'episodes' if success else 'rejected'
        dst = self.dir.parent.parent / bucket / self.dir.name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(self.dir), str(dst))
        return dst


def record_placement(ep: Path, feat: dict) -> bool:
    """Store the pre-measured u/v inside the episode so the coverage grid can see it."""
    if not feat or feat.get('u') is None:
        return False
    try:
        with (ep / 'detections.jsonl').open('a') as fh:
            fh.write(json.dumps({'i': -1, 'frame': '', 'precheck': True,
                                 'features': {'u': feat['u'], 'v': feat.get('v'), 'w': feat.get('w'),
                                              'score': feat.get('score'), 'status': 'PRECHECK'}}) + '\n')
        return True
    except OSError:
        return False


CLOSE_FIT = ROOT / 'data/close_pose_fit.json'
SERVO_GAINS = ROOT / 'data/servo_gains.json'      # last good (g6, g4), used when the probe fails
TABLE_PLANE = ROOT / 'data/table_plane_base.json'  # measured by scripts/table_calib.py
CLOSE_HINTS = ROOT / 'data/close_hints.json'       # per-object median close pose
CLOSE_TOOLPOINT = ROOT / 'data/close_toolpoint_fit.json'  # per-object (u,v) -> tool point (x, z)
ID3_RANGE = ROOT / 'data/close_id3_range.json'      # per-object demonstrated wrist-pitch envelope


def table_z(x: float, y: float, margin: float | None = None) -> float | None:
    """Table height at (x, y) in the base frame, plus the safety margin. None = not calibrated."""
    try:
        d = json.loads(TABLE_PLANE.read_text())
    except (OSError, ValueError):
        return None
    m = d.get('margin_m', 0.004) if margin is None else margin
    return d['a'] * x + d['b'] * y + d['c'] + m
ID5_LIFT_CAP = 560.0        # do not raise the tip above the HOME height while correcting
Z_MIN_MM = 26               # tool point may never be predicted below this (fingertips hang
                            # ~25 mm lower). A pulse floor on ID5 cannot express this: ID5 218
                            # with ID3 222 is far above the table, while ID5 250 with ID3 110 can
                            # already touch it (2026-11-15).
                            # are already in the table (2026-11-13 10:45 ground down to 182)


def hint_pose(obj: str | None, u: float, v: float, id5_offset: float = 0.0) -> dict | None:
    """Nearest-5 demonstrated close pose for THIS object at (u, v).

    data/close_pose_fit.json is a single global fit made from 73 orange episodes; using it for
    every object was 30-100 pulses wrong (green block u197 wanted ID4 541, the fit said 571).
    The hint table is per object and keyed by (u, v), so prefer it whenever it exists.
    """
    if not obj:
        return None
    try:
        tab = json.loads(CLOSE_HINTS.read_text()).get(obj) or []
    except (OSError, ValueError):
        return None
    if not tab:
        return None
    near = sorted(tab, key=lambda r: (r[0] - u) ** 2 + (r[1] - v) ** 2)[:5]
    med = [float(np.median(c)) for c in zip(*near)]
    out = {'ID3': med[2], 'ID4': med[3], 'ID5': med[4] + id5_offset, 'ID6': med[5]}
    for name in out:                                    # keep the servo envelope
        lo, hi = ENVELOPE[name[2]]
        out[name] = max(float(lo), min(float(hi), out[name]))
    return out


def close_fit_pose(u: float, v: float, id5_offset: float = 0.0, obj: str | None = None) -> dict | None:
    """Expected (ID3, ID4, ID5, ID6) at the closing moment for an object seen at u, v.

    Fitted on 73 orange episodes (leave-one-out MAE ID3 30 / ID4 38 / ID5 20 / ID6 5 pulses).
    The policy stops 13-14 cm short in X and 5-8 cm high (2026-11-12 runs), so we use this
    only as a pre-close correction, not as a replacement for the policy.
    """
    try:
        fit = json.loads(CLOSE_FIT.read_text())
    except (OSError, ValueError):
        return None
    own = hint_pose(obj, u, v, id5_offset)
    if own is not None:
        return own
    coef = np.array(fit['coef'], dtype=float)
    feats = np.array([u, v, u * v, u * u, v * v, 1.0], dtype=float)
    pose = feats @ coef
    out = {}
    for i, name in enumerate(fit['axes']):
        lo, hi = fit['clamp'][name]
        val = pose[i] + (id5_offset if name == 'ID5' else 0.0)
        out[name] = float(max(lo, min(hi, val)))
    return out


def id3_bounds(obj: str | None) -> tuple[int, int] | None:
    """Demonstrated ID3 range (p1-15 .. p95+15) for this object, or None.

    The policy occasionally presses the wrist well past anything in the data (red block at
    ID3 307 while every demonstration closed at 94-255), which puts the jaw tip on the table
    even when the jaws still grip the block. Clamp instead of trusting it.
    """
    if not obj:
        return None
    try:
        entry = json.loads(ID3_RANGE.read_text()).get(obj)
    except (OSError, ValueError):
        return None
    return (entry['ID3_min'], entry['ID3_max']) if entry else None


class ChunkBlender:
    """Temporal ensembling of overlapping action chunks.

    The policy returns 50 future poses per call, but only the first 1-2 are executed; every call
    therefore predicts the same wall-clock step again, with the older calls having seen less of
    the scene. Averaging them with a recency weight (w = exp(-age/tau)) smooths the jitter of a
    single call, which is exactly what "action chunk re-planning and blending" bought on a real
    robot elsewhere (76% -> 93% success, same checkpoint, Dream Machines 2026-09).

    Keyed by ABSOLUTE step index so a call at t that predicts t+3 and a call at t+2 that predicts
    t+3 are averaged for the same instant, not for the same row of their own horizon.
    """

    def __init__(self, tau: float = 1.0, max_age: int = 8):
        self.tau = max(0.2, tau)
        self.max_age = max(2, max_age)
        self.acc: dict[int, tuple[float, np.ndarray]] = {}

    def add(self, step: int, axes: dict, deltas: np.ndarray) -> None:
        base = np.array([float(axes[a]) for a in AXES])
        # A row j of this horizon IS the prediction for step+j, so its age when that moment
        # arrives is exactly j. Limiting j < max_age is what actually caps the number of votes
        # to BLEND: without it every call in the last 50 steps votes (weight ~exp(-age/tau)) and
        # --blend had no effect beyond pruning stale keys (found 2026-11-22).
        for j in range(min(len(deltas), self.max_age)):
            t = step + j
            w = math.exp(-j / self.tau)
            tot, vec = self.acc.get(t, (0.0, np.zeros(len(AXES))))
            self.acc[t] = (tot + w, vec + w * (base + deltas[j]))
        for t in [t for t in self.acc if t < step - self.max_age]:
            del self.acc[t]

    def target(self, t: int) -> np.ndarray | None:
        if t not in self.acc:
            return None
        tot, vec = self.acc[t]
        return vec / tot if tot > 0 else None

    def clear(self) -> None:
        self.acc.clear()


def _fk_xz(axes: dict) -> tuple[float, float]:
    p = K.fk({k: float(axes[k]) for k in AXES})
    return p[0] * 1000.0, p[2] * 1000.0


def forward_step(axes: dict, dx_mm: float, dz_mm: float = 0.0,
                 limit: int = 25) -> dict:
    """Joint deltas that move the tool point by (dx_mm, dz_mm), clamped.

    Numeric Jacobian on ID3/ID4/ID5 (the three axes that move the tip in the
    vertical plane), damped least squares, then a hard clamp so one attempt can
    never travel more than ~10 mm.  Measured sensitivities at a typical close
    pose: ID3 +10 pulse -> x +5.4 / z +2.8 mm, ID4 +10 -> x -3.6 / z -6.1,
    ID5 +10 -> x -0.8 / z +7.0.
    """
    base_x, base_z = _fk_xz(axes)
    cols = []
    for ax in ('3', '4', '5'):
        probe = {k: float(v) for k, v in axes.items()}
        probe[ax] += 5.0
        x, z = _fk_xz(probe)
        cols.append([(x - base_x) / 5.0, (z - base_z) / 5.0])
    J = np.array(cols, dtype=float)                      # (3 axes, 2 outputs)
    b = np.array([dx_mm, dz_mm], dtype=float)
    lam = max(1e-3, 1e-3 * float(np.trace(J @ J.T)))      # damping: stay near the current pose
    d = np.linalg.solve(J @ J.T + lam * np.eye(3), J @ b)
    d = np.clip(d, -limit, limit)
    return {ax: int(round(d[i])) for i, ax in enumerate(('3', '4', '5'))
            if abs(d[i]) >= 1}


def close_toolpoint(obj: str | None, u: float, v: float) -> tuple[float, float] | None:
    """Demonstrated tool point (x, z in mm from the arm base) for an object seen at u, v.

    Joint-space fits are ambiguous here (a 5-DOF arm reaches the same pixel with many joint
    combinations: leave-one-out ID4 error 38 pulses). The task only constrains where the jaws
    are, so the fit is on the tool point itself: 5.4 mm x / 4.7 mm z for the green block.
    """
    if not obj:
        return None
    try:
        tab = json.loads(CLOSE_TOOLPOINT.read_text())
    except (OSError, ValueError):
        return None
    entry = tab.get(obj)
    if not entry:
        return None
    feats = np.array([u, v, u * v, u * u, v * v, 1.0])
    xz = feats @ np.array(entry['coef'], dtype=float)
    return float(xz[0]), float(xz[1])


# Object colours for the pre-close servo. A new object = a new row (or --servo-hsv), not new
# code. Values are HSV degrees: (h_lo, h_hi, s_min, v_min); two ranges means red wraps at 0.
SERVO_COLORS = {
    'orange': [(5, 28, 110, 70)],
    # red wraps at 0 deg: the 30 mm block sits at H 0-10, the red CYLINDER at H 353-356
    # (measured 2026-11-15). The old second range 168-180 was cyan - it matched nothing.
    'red':    [(345, 360, 100, 40), (0, 15, 100, 40)],
    'yellow': [(28, 40, 110, 90)],
    # measured on the green_block_30mm wrist frame 2026-11-15: H ~160 (teal-green), S 168/255,
    # V 70/255 - the old 40-85 range matched ZERO pixels of the real block
    'green':  [(60, 190, 100, 30)],
    # measured on blue_cuboid_30mm frames 2026-11-15: H ~226-230 deg, S 255/255, V 40-80
    'blue':   [(200, 255, 140, 30)],
    'purple': [(130, 165, 80, 40)],
    # navy pen body, measured on 5 pen_10mm episodes: h 224-230, s 70%, v 29-38
    'navy':   [(195, 252, 65, 20)],
}


def object_uv(image, preset: str = 'orange', hsv: str | None = None, min_area: int = 300):
    """Centroid of the target object via the largest colour blob in the frame.

    The former version averaged every matching pixel, so scattered matches on the gripper
    (dark plastic has the same low value as a navy pen) dragged the centroid away. Taking the
    largest connected component fixed that: pen closes land at u 373 v 320-355 (2026-11-14).
    ``hsv`` is "h_lo,h_hi,s_min,v_min" (optionally also ",h_lo2,h_hi2").
    """
    ranges = SERVO_COLORS.get(preset, SERVO_COLORS['orange'])
    if hsv:
        v = [float(x) for x in hsv.replace(' ', '').split(',')]
        ranges = [(v[0], v[1], v[2], v[3])] + ([(v[4], v[5], v[2], v[3])] if len(v) >= 6 else [])
    a = np.asarray(image.convert('HSV'), dtype=int)
    h, s_, v_ = a[..., 0] * 360 / 255.0, a[..., 1], a[..., 2]
    m = np.zeros(h.shape, np.uint8)
    for h_lo, h_hi, s_min, v_min in ranges:
        m[((h >= h_lo) & (h <= h_hi) & (s_ >= s_min) & (v_ >= v_min))] = 1
    try:
        import cv2
        n, _, stats, cents = cv2.connectedComponentsWithStats(m, 8)
        if n <= 1:
            return None
        idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if int(stats[idx, cv2.CC_STAT_AREA]) < min_area:
            return None
        return (float(cents[idx][0]), float(cents[idx][1]))
    except Exception:                                   # noqa: BLE001 - no cv2: plain median
        ys, xs = np.nonzero(m)
        if len(xs) < min_area:
            return None
        return (float(np.median(xs)), float(np.median(ys)))


def object_stats(image, preset: str = 'orange', hsv: str | None = None, min_area: int = 300):
    """(u, v, w, h) of the largest colour blob, or None.

    Used for the start pose too: the server's red detector returns None for a navy pen, and
    the close fit needs u/v (2026-11-14 02:33 aborted with "视野里没有木块").
    """
    ranges = SERVO_COLORS.get(preset, SERVO_COLORS['orange'])
    if hsv:
        v = [float(x) for x in hsv.replace(' ', '').split(',')]
        ranges = [(v[0], v[1], v[2], v[3])] + ([(v[4], v[5], v[2], v[3])] if len(v) >= 6 else [])
    a = np.asarray(image.convert('HSV'), dtype=int)
    h, s_, v_ = a[..., 0] * 360 / 255.0, a[..., 1], a[..., 2]
    m = np.zeros(h.shape, np.uint8)
    for h_lo, h_hi, s_min, v_min in ranges:
        m[((h >= h_lo) & (h <= h_hi) & (s_ >= s_min) & (v_ >= v_min))] = 1
    try:
        import cv2
        n, _, stats, cents = cv2.connectedComponentsWithStats(m, 8)
        if n <= 1:
            return None
        idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if int(stats[idx, cv2.CC_STAT_AREA]) < min_area:
            return None
        return (float(cents[idx][0]), float(cents[idx][1]),
                int(stats[idx, cv2.CC_STAT_WIDTH]), int(stats[idx, cv2.CC_STAT_HEIGHT]))
    except Exception:                                   # noqa: BLE001
        ys, xs = np.nonzero(m)
        if len(xs) < min_area:
            return None
        return (float(np.median(xs)), float(np.median(ys)),
                int(xs.max() - xs.min()), int(ys.max() - ys.min()))


def parse_targets(text: str) -> dict:
    """'3=200 4=560 iD5=400' -> {'3': 200, '4': 560, '5': 400}"""
    out = {}
    for tok in text.replace(',', ' ').split():
        if '=' not in tok:
            continue
        k, v = tok.split('=', 1)
        k = k.strip().lower().lstrip('i').lstrip('d')
        if k in AXES:
            try:
                out[k] = int(float(v))
            except ValueError:
                pass
    return out


def home_fast(channel, tol: int = 20, attempts: int = 2, quiet: bool = False):
    """Go HOME in one publish per attempt instead of chunked 20-pulse rounds.

    move_to(chunk=20) needs 8-12 round trips for a 300-pulse return (~6-9 s with the ssh
    channel). One apply with max_step=400 does it in ~2 s, and a second attempt cleans up the
    dead-band residual. Returns the final axes or None.
    """
    last = None
    for i in range(attempts):
        cur, _ = read_axes(channel, quiet=True)
        if cur is None:
            return last
        deltas = {k: int(HOME[k]) - int(cur[k]) for k in ('2', '3', '4', '5', '6')
                  if abs(int(HOME[k]) - int(cur[k])) > 6}
        if not deltas:
            return cur
        channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 400,
                      'tolerance': tol, 'duration': 2.0})
        last = cur
    cur, _ = read_axes(channel, quiet=True)
    return cur or last


def close_and_probe(channel, start_id1, args):
    """Close in +close_step increments from the host, until the jaws stall.

    Not the server's `grab`: that runs up to 12 move_to calls inside one command and
    blew the 30 s client timeout on 2026-11-08 09:0x (ChannelError: no_reply).
    Stepping from the host keeps every request short, lets us print each increment,
    and lets us require TWO consecutive near-zero advances before calling it contact
    - a single small step is usually the ~25 pulse servo deadband (2026-11-03 fix 27e4edc).
    """
    if args.close_mode == 'single':
        reply = channel.call({'cmd': 'open', 'to': int(args.max_id1), 'tolerance': 16})
        return {'mode': 'single', 'status': reply.get('status'),
                'id1': (reply.get('after') or {}).get('1')}
    cur, trail, stalls = int(start_id1), [], 0
    target = min(args.max_id1, cur + args.close_step)
    for _ in range(args.close_rounds):
        reply = channel.call({'cmd': 'open', 'to': target, 'tolerance': 12})
        got = (reply.get('after') or {}).get('1')
        if got is None:
            axes, _ = read_axes(channel)
            got = int(axes['1']) if axes else cur
        got = int(got)
        advance = got - cur
        trail.append({'target': target, 'id1': got, 'advance': advance})
        print(f'      闭爪 {cur} → {got}（目标 {target}，推进 {advance:+d}）', flush=True)
        if advance < args.contact_advance:
            stalls += 1
            if stalls >= 2:
                if got >= args.empty_id1:
                    # jaws are essentially at the mechanical stop: they closed on nothing.
                    # 624 vs max_id1 640 used to count as "contact" (threshold max-12) and no
                    # retry ever ran (2026-11-12 23:46). A 45 mm orange cannot close to 624.
                    return {'mode': 'step', 'status': 'FREE', 'contact': False,
                            'id1': got, 'trail': trail}
                return {'mode': 'step', 'status': reply.get('status'), 'contact': True,
                        'id1': got, 'trail': trail}
        else:
            stalls = 0
        if got >= args.max_id1 - 3:
            break
        cur = got
        target = min(args.max_id1, got + args.close_step)
    return {'mode': 'step', 'status': 'FREE', 'contact': False, 'id1': cur, 'trail': trail}


def close_with_retries(channel, start_id1, args, start_id5, row, min_id5=None, fit=None,
                       start_uv=None):
    """Probe for contact; if the jaws closed on nothing, descend 40 pulse and try again.

    On 2026-11-08 07:35 a single close stopped at ID1 366 (empty). The contact probe
    reports FREE when the jaws reach --max-id1 without stalling, so use that as
    feedback instead of lifting on a guess.
    """
    attempts = []
    id5 = start_id5
    blind_tries = 0        # no tool-point fit for this object: try both directions, extend first
    for n in range(args.close_retries + 1):
        try:
            probe = close_and_probe(channel, start_id1, args)
        except Exception as exc:                      # no_reply / ssh blip: do not lift blind
            print(f'    !! 闭爪中断：{type(exc).__name__}: {str(exc)[:160]}', flush=True)
            probe = {'mode': 'step', 'status': 'CHANNEL_ERROR', 'contact': None,
                     'id1': None, 'error': type(exc).__name__}
        probe['id5'] = id5
        attempts.append(probe)
        if probe.get('status') in ('REFUSED', 'CHANNEL_ERROR') or probe.get('mode') == 'single':
            break
        closed_id1 = int(probe.get('id1') or 0)
        if closed_id1 >= args.empty_id1:
            probe['contact'] = False        # jaws met each other, not the object
        if probe.get('contact'):
            break
        if n == args.close_retries:
            break
        # Where is the miss? If the arm is still short in X, closing 4 cm lower will miss
        # the same way (2026-11-12 23:24 closed at ID4 680 vs the demonstrated 592-629 and
        # grabbed air behind the orange). Move along the axis that is actually short.
        axes, _ = read_axes(channel)
        if axes is None:
            break
        target6 = (fit or {}).get('ID6')
        retry = None
        if target6 is not None and abs(axes['6'] - target6) > 25:
            step6 = int(max(-40, min(40, target6 - axes['6'])))
            retry = ('6', int(axes['6']) + step6, f'横移 ID6 {axes["6"]}→{int(axes["6"]) + step6}')
        elif fit and all(k in fit for k in ('ID3', 'ID4', 'ID5', 'ID6')):
            # Compare TOOL POINTS, not joint values: ID3 (wrist pitch) and ID4 (extension) are
            # coupled, so ID4 alone reads 10-15 cm off when the wrist pitch differs - that
            # mistake once "diagnosed" a red-cylinder miss as overshoot when the jaws were
            # only 8 mm too high (2026-11-18 audit of 13 empty grasps).
            here = K.fk({k: float(axes[k]) for k in AXES})
            tp = close_toolpoint(args.object, float(start_uv[0]), float(start_uv[1])) \
                if start_uv and start_uv[0] is not None else None
            if tp is not None:
                there_x, there_z = tp                    # validated fit, 5-8 mm LOO error
                dx, dz = here[0] * 1000.0 - there_x, here[2] * 1000.0 - there_z
            else:
                # New object without a tool-point fit: the fallback fit is orange-only and can
                # be 10 cm off, so instead of trusting its sign, cover both directions -
                # extend on the first retry, pull back on the next, and say so in the log.
                dx = dz = 0.0
                blind_tries += 1
                if blind_tries == 1:
                    dx = -60.0
                else:
                    dx = +60.0
                print(f'    （{args.object} 还没有工具点拟合，第 {blind_tries} 次盲试：'
                      f'{"往前伸" if dx < 0 else "往回收"}）', flush=True)
            if dx < -15:
                retry = ('4', int(axes['4']) - 30, f'往前伸 ID4 {axes["4"]}→{int(axes["4"]) - 30}'
                         f'（工具点还差 {abs(dx):.0f} mm）')
            elif dx > 15:
                retry = ('4', int(axes['4']) + 30, f'往回收 ID4 {axes["4"]}→{int(axes["4"]) + 30}'
                         f'（工具点超出 {dx:.0f} mm）')
            elif dz > 15 and (min_id5 is None or axes['5'] - 25 >= int(min_id5)):
                retry = ('5', int(axes['5']) - 25, f'下探 ID5 {axes["5"]}→{int(axes["5"]) - 25}'
                         f'（高了 {dz:.0f} mm）')
        if retry is None:
            print('    !! 空夹，但已在示范闭爪位形附近（ID4/ID5/ID6 都不缺），再探也是空', flush=True)
            break
        print(f'    !! 空夹（ID1 到 {probe.get("id1")} 没碰到东西）→ 张开再 {retry[2]}', flush=True)
        # Re-open first: a probe that ends at 624+ can never grab anything on the next pass.
        move_to(channel, {'1': max(int(ID1_RANGE[0]), int(args.reopen_id1))}, chunk=20, sink=None)
        move_to(channel, {retry[0]: retry[1]}, chunk=20, sink=None)
        axes, _ = read_axes(channel)
        if axes is None:
            break
        id5 = int(axes['5'])
        start_id1 = int(axes['1'])
    row['close_attempts'] = attempts
    return attempts[-1]


def flex_ik(x, y, z, pitch_deg, window=90, step=2.0):
    """IK at the requested pitch, else the nearest reachable one within +/- window."""
    for k in range(int(window / step) + 1):
        for sgn in ((1,) if k == 0 else (-1, 1)):
            p = K.ik(x, y, z, pitch_deg + sgn * k * step)
            if p is not None and all(0 <= v <= 1000 for v in p.values()):
                return p, pitch_deg + sgn * k * step
    return None, None


def lift_vertical(channel, axes: dict, dz_mm: int = 80, steps: int = 4) -> dict:
    """Raise the grasp point straight up, keeping x/y (what pressing 'l' does in collection).

    The old lift was ID3 -30, which the load often ate down to -20: the object barely left
    the table. This moves the tool point up in dz_mm/steps chunks with a free pitch.
    """
    if not axes:
        return axes
    x, y, z, _, pt = K.fk(axes)
    cur = dict(axes)
    for i in range(1, steps + 1):
        zi = z + (dz_mm / 1000.0) * i / steps
        pose, used = flex_ik(x, y, zi, pt)
        if pose is None:
            print(f'   抬升到顶：z={z * 1000:.0f} mm', flush=True)
            break
        pt = used
        target = {k: int(cur[k]) for k in AXES}
        for k in ('3', '4', '5', '6'):
            target[k] = int(pose[k])
        move_to(channel, target, chunk=20, sink=None)
        a, _ = read_axes(channel)
        if a is not None:
            cur = a
        print(f'   抬升 {i}/{steps} → z={K.fk(cur)[2] * 1000:.0f} mm', flush=True)
    return cur


def lift_fast(channel, axes: dict, dz_mm: int, duration: float = 1.2) -> dict:
    """Raise the tool point by dz_mm in ONE publish (was: 2-4 chunked move_to rounds).

    Lifting after the grasp and after the release were the slowest parts of an episode
    (2 x ~3 s). One IK solve + one apply at max_step 400 does the same in ~1.3 s.
    """
    if not axes:
        return axes
    x, y, z, _, pt = K.fk(axes)
    pose, _ = flex_ik(x, y, z + dz_mm / 1000.0, pt)
    if pose is None:
        return axes
    deltas = {k: int(pose[k]) - int(axes[k]) for k in ('3', '4', '5', '6')
              if abs(int(pose[k]) - int(axes[k])) > 2}
    if deltas:
        channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 400,
                      'tolerance': 18, 'duration': duration})
    after, _ = read_axes(channel, quiet=True)
    return after or axes


def place_back_and_home(channel, close_axes: dict, args) -> bool:
    """Object back down, open, one lift, one HOME command — four publishes, like the
    collection reset. Everything is timed so a slow step is visible."""
    if not close_axes:
        print('   !! 没有闭爪位形记录，跳过放回', flush=True)
        return False
    t0 = time.time()
    x, y, z, _, pt = K.fk(close_axes)
    pose, _ = flex_ik(x, y, z, pt)
    if pose:
        target = {k: int(close_axes[k]) for k in AXES}
        for k in ('3', '4', '5', '6'):
            target[k] = int(pose[k])
        deltas = {k: target[k] - int(close_axes[k]) for k in ('2', '3', '4', '5', '6')
                  if abs(target[k] - int(close_axes[k])) > 2}
        if deltas:
            channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 300, 'tolerance': 20})
    print(f'   放回 {time.time() - t0:.1f}s', flush=True)
    # Lower a little before opening so the object is released closer to the table and rolls
    # less (it used to be dropped from grip height, ~2 cm up). Never below the ID5 floor.
    if args.place_lower_mm > 0:
        # The tool point sits ~25 mm above the fingertips, so a "small" lowering can put the
        # fingers through the table: grasp z 17.4 mm - 10 mm = 7.4 mm pushed the base up on
        # 2026-11-14 09:19. Never go below the place floor.
        floor_z = args.place_z_floor_mm / 1000.0
        target_z = max(floor_z, z - args.place_lower_mm / 1000.0)
        skip_lower = target_z >= z - 0.001
        cur_a, _ = read_axes(channel, quiet=True)
        if skip_lower:
            print(f'   放回不下放（工具点 z={z * 1000:.0f} mm 已在下限 '
                  f'{floor_z * 1000:.0f} mm 附近）', flush=True)
        elif cur_a is not None:
            low_pose, _ = flex_ik(x, y, target_z, pt)
            if low_pose:
                deltas = {k: int(low_pose[k]) - int(cur_a[k]) for k in ('3', '4', '5', '6')
                          if abs(int(low_pose[k]) - int(cur_a[k])) > 3}
                if deltas:
                    channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 120,
                                  'tolerance': 20})
                    print(f'   下放到 z={target_z * 1000:.0f} mm'
                          f'（少落 {(z - target_z) * 1000:.0f} mm）', flush=True)
                    # verify with FK: a servo that lags can end up lower than asked
                    chk, _ = read_axes(channel, quiet=True)
                    if chk is not None:
                        z_now = K.fk(chk)[2]
                        if z_now < floor_z - 0.002:
                            print(f'   !! 实测 z={z_now * 1000:.0f} mm 低于下限，抬回', flush=True)
                            safe, _ = flex_ik(x, y, floor_z, pt)
                            if safe:
                                channel.call({'cmd': 'apply',
                                              'deltas': {k2: int(safe[k2]) - int(chk[k2])
                                                         for k2 in ('3', '4', '5', '6')
                                                         if abs(int(safe[k2]) - int(chk[k2])) > 3},
                                              'max_step': 120, 'tolerance': 20})
    t1 = time.time()
    got = channel.call({'cmd': 'open', 'to': int(args.reopen_id1), 'tolerance': 16})
    print(f'   张爪 → ID1={(got.get("after") or {}).get("1")}  {time.time() - t1:.1f}s', flush=True)
    t2 = time.time()
    up, _ = flex_ik(x, y, z + 0.060, pt)
    if up:
        deltas = {k: int(up[k]) - int(pose[k]) for k in ('3', '4', '5', '6')} if pose else {}
        if deltas:
            channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 300, 'tolerance': 20})
    print(f'   升起 {time.time() - t2:.1f}s', flush=True)
    t3 = time.time()
    # The servo needs real time for a big jump: one publish with duration 2 s (the same
    # parameters the manual reset uses), then two residual corrections so it really lands
    # on HOME instead of stopping halfway (2026-11-10 13:47: ID4 704 vs 825).
    reply = {}
    for attempt in range(3):
        cur, _ = read_axes(channel)
        if cur is None:
            break
        deltas = {k: int(HOME[k]) - int(cur[k]) for k in ('2', '3', '4', '5', '6')
                  if abs(int(HOME[k]) - int(cur[k])) > 6}
        if not deltas:
            break
        reply = channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 400,
                              'tolerance': 20, 'duration': 2.0 if attempt == 0 else 1.5})
    channel.call({'cmd': 'open', 'to': int(HOME['1']), 'tolerance': 16})
    after, _ = read_axes(channel)
    if after:
        print('   HOME ' + ' '.join(f'{k}={after[k]}' for k in ('2', '3', '4', '5', '6', '1'))
              + f'  {time.time() - t3:.1f}s', flush=True)
    print(f'   放回+回HOME 合计 {time.time() - t0:.1f}s', flush=True)
    return reply.get('status') != 'BUS_SILENT'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', type=Path, help='local .pth policy (required unless --policy remote)')
    ap.add_argument('--policy', choices=('local', 'remote'), default='local',
                    help='remote = ask an openpi websocket server for actions (3B SLA model)')
    ap.add_argument('--server', default='127.0.0.1:18000', help='host:port of the websocket policy server')
    ap.add_argument('--samples', type=int, default=1,
                    help='remote policy: sample N times and take the per-step median (kills sampling outliers)')
    ap.add_argument('--prompt', default='grasp the object on the table', help='language prompt for the remote policy')
    ap.add_argument('--steps', type=int, default=15)
    ap.add_argument('--servo', action='store_true', default=True,
                    help='before closing, servo the orange to u/v 394/338 with an online 2x2 Jacobian')
    ap.add_argument('--no-servo', dest='servo', action='store_false')
    ap.add_argument('--servo-color', default='orange', choices=sorted(SERVO_COLORS),
                    help='colour preset used by the host-side servo detection')
    ap.add_argument('--servo-hsv', default=None,
                    help='"h_lo,h_hi,s_min,v_min" (optionally also ",h_lo2,h_hi2") to override the preset')
    ap.add_argument('--servo-min-area', type=int, default=300,
                    help='largest colour blob must cover this many pixels (a 10 mm pen needs 250)')
    ap.add_argument('--servo-tol-u', type=float, default=6.0,
                    help='lateral tolerance in px. The orange is 45 mm and the jaw opens 45 mm, '
                         'so 18 px (9 mm) is too loose: a fingertip lands on the fruit')
    ap.add_argument('--servo-tol-v', type=float, default=18.0)
    ap.add_argument('--servo-u', type=float, default=394.0)
    ap.add_argument('--servo-v', type=float, default=338.0)
    ap.add_argument('--path-fix', action='store_true', default=True,
                    help='shape ID6 along the descent so it does not arrive laterally short')
    ap.add_argument('--no-path-fix', dest='path_fix', action='store_false')
    ap.add_argument('--place-z-floor-mm', type=int, default=26,
                    help='never put the tool point lower than this when placing the object back; '
                         'the fingertips hang ~25 mm below it')
    ap.add_argument('--release-lift-mm', type=int, default=40,
                    help='with --no-place-back: lift this many mm, open, go HOME (no table '
                         'contact; the operator can catch the object)')
    ap.add_argument('--place-lower-mm', type=int, default=10,
                    help='lower this many mm before opening the jaws on place-back, so the '
                         'object is released near the table instead of dropping from grip height')
    ap.add_argument('--accum-min', type=int, default=16,
                    help='execute an axis only once the accumulated command reaches this many '
                         'pulses; the model ramps 8-17/step and move_to ignores <12')
    ap.add_argument('--hint', action='store_true', default=None,
                    help='print the median close pose of this object (from our own episodes) '
                         'so the operator knows where to put ID4/ID5 when correcting')
    ap.add_argument('--guards', choices=('full', 'minimal'), default='full',
                    help='full = every safety guard (validation); minimal = collection: only the '
                         'servo envelope stays, the operator is watching. Sets z-min=0, '
                         'depth-stall=0, close-retries=0, min-approach=0, no fit/servo/path-fix')
    ap.add_argument('--blend', type=int, default=0,
                    help='0=off. Average the overlapping predictions of the last N calls '
                         '(temporal ensembling); literature: same checkpoint 76%% -> 93%%')
    ap.add_argument('--blend-tau', type=float, default=1.0,
                    help='recency weight decay, w = exp(-age/tau); smaller = trust the newest call')
    ap.add_argument('--close-gap-max', type=float, default=10.0,
                    help='close only when the pose is within this many pulses of the plan\'s '
                         'close pose; 25 was too loose (11 mm high = above a 30 mm block)')
    ap.add_argument('--close-lookahead', type=int, default=6,
                    help='close now if the plan closes within this many steps; the model puts the '
                         'close 3-6 steps into its horizon and we only execute the first 2')
    ap.add_argument('--id3-clamp', action='store_true',
                    help='opt-in: clamp ID3 to the demonstrated range per object. Off by default '
                         'so the policy is free to solve the pose itself')
    ap.add_argument('--close-z-min-mm', type=float, default=0.0,
                    help='opt-in: lift before closing when the tip is below this height. Off by '
                         'default - the policy should learn the height from the demonstrations; '
                         'enable it only to protect a long unattended run')
    ap.add_argument('--z-min-mm', type=int, default=Z_MIN_MM,
                    help='minimum predicted tool-point height above the base plane (mm). Replaces '
                         'the old ID5 pulse floor, which was wrong at every pose that was not the '
                         'one it was tuned at. 0 disables the check')
    ap.add_argument('--id5-floor', type=int, default=0,
                    help='(deprecated, ignored) the old pulse floor')
    ap.add_argument('--close-id5-offset', type=int, default=12,
                    help='close this many pulses ABOVE the fitted ID5. The 45 mm orange barely '
                         'fits the 45 mm jaw opening, so a 10 mm lateral error lands a fingertip '
                         'on top of the fruit and pushes it away; gripping 10-15 pulses higher '
                         'uses the narrower part of the orange (2026-11-13)')
    ap.add_argument('--close-fix', action='store_true', default=True,
                    help='before closing, correct ID3/ID4/ID5 to the demonstrated close pose '
                         'for the observed u/v (data/close_pose_fit.json)')
    ap.add_argument('--no-close-fix', dest='close_fix', action='store_false')
    ap.add_argument('--chunk', type=int, default=1, help='how many predicted moves to execute per frame')
    ap.add_argument('--id3-step', type=int, default=50,
                    help='max ID3 pulses per step (data median 13, p99 91; the old CAP 95 was too coarse)')
    ap.add_argument('--start-shift', default=None, metavar='"6:+12"',
                    help='起步偏移：回 HOME 之后、开跑之前，把指定的轴微调这么多 pulse。'
                         '用于抵消"未训练物体系统性偏 42 mm"这类常数偏差（正数=往枢轴正向转）')
    ap.add_argument('--object-height-mm', type=float, default=None,
                    help='物体顶面高度（mm）。不给则开局用 D435i 自动测（背景差分 + 桌面线），'
                         '测不到就用 data/object_heights.json 的默认值。作为第 7 维 state 喂给模型')
    ap.add_argument('--tip-height-log', action='store_true',
                    help='每集记录"模型闭爪时指尖离桌面多高"（用 data/tip_height_fit.json），'
                         '只记录、不改变行为')
    ap.add_argument('--auto-lift-answer', choices=('y', 'n'), default=None,
                    help='无人值守时直接给出"木块跟着起来了吗"的答案（有人看着就别用）')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--no-home', action='store_true', help='start from the current pose')
    ap.add_argument('--place-back', dest='place_back', action='store_true', default=True,
                    help='after the success question put the object back, open, rise and go HOME '
                         '(default on; --no-place-back disables)')
    ap.add_argument('--no-place-back', dest='place_back', action='store_false')
    ap.add_argument('--depth-stall-abort', type=int, default=2,
                    help='stop when ID5 was commanded down but the servos could not move (table '
                         'contact) this many times in a row. 0 disables. This is contact detection, '
                         'not a depth limit: it never fires while the arm is still moving')
    ap.add_argument('--id5-step', type=int, default=50,
                    help='max ID5 pulses commanded per control step. Demos descend ~20/step; '
                         'the clamp CAP is 100, i.e. 5x coarser than the data')
    ap.add_argument('--min-approach', type=int, default=60,
                    help='a close is only honoured after ID5 has descended this much from the start '
                         'pose; otherwise the step is forced down (guards against closing at HOME)')
    ap.add_argument('--ext-policy', choices=('wrist', 'auto', 'off'), default='wrist',
                    help='what to feed as cam_high at inference: wrist = same as before (ours3), '
                         'auto = D435i frame if available else a black slot (ours4+), off = wrist')
    ap.add_argument('--forward-fix', type=float, default=0.0,
                    help='闭爪前若工具点与示范差超过这个 mm 数（且 <= --forward-fix-max）就先修正，'
                         '0=关闭。2026-12-03 实测失败集 dx 中位 -13 mm')
    ap.add_argument('--forward-fix-max', type=float, default=25.0,
                    help='超过这个 mm 数就不修（照原样闭爪），避免在大偏差上反复试')
    ap.add_argument('--auto-close-pulse', type=float, default=15.0,
                    help='靠近 3 次仍差不超过这个 pulse 数就自动闭爪（不再问人）；0=每次都问')
    ap.add_argument('--depth-slot', choices=('wrist', 'depth', 'auto'), default='wrist',
                    help='第三个图像槽喂什么：wrist=腕部图复制（老模型），depth=D435i 深度编码图，'
                         'auto=有深度就用深度。只有用深度训过的模型才该选 depth')
    ap.add_argument('--save-ext', action='store_true',
                    help='also store one D435i frame per snapshot (frames/NNN_ext.jpg); the '
                         'third-person view goes into cam_high when the dataset is converted')
    ap.add_argument('--dagger', action='store_true',
                    help='record the session in data/collect format and accept manual targets '
                         '(e.g. "3=200 4=560") so corrections become training samples')
    ap.add_argument('--object', default='unknown_object', help='object class name for --dagger')
    ap.add_argument('--skip-detect', action='store_true',
                    help='do not require the red-block detector to find anything (OOD objects: orange, bottle)')
    # No depth floor: contact depth depends on the object and its position. ID5 is only
    # clamped to the servo envelope (135..875), same as every other axis.

    ap.add_argument('--lift-steps', type=int, default=2, help='how many chunks the lift is split into')
    ap.add_argument('--lift-mm', type=int, default=40,
                    help='post-close vertical lift in mm (collection used the l command, ~30 mm per press)')
    ap.add_argument('--empty-id1', type=int, default=628,
                    help='ID1 at or above this means the jaws closed on nothing (orange grips '
                         'land at 480-600)')
    ap.add_argument('--max-id1', type=int, default=640,
                    help='close probe target; 660 is the servo limit, 30 mm block stops near 500')
    ap.add_argument('--close-step', type=int, default=50,
                    help='pulse per close increment; below ~30 the servo deadband eats the move')
    ap.add_argument('--close-rounds', type=int, default=12, help='close increments per attempt')
    ap.add_argument('--contact-advance', type=int, default=10,
                    help='advance below this counts as a stall; two in a row = contact')
    ap.add_argument('--reopen-id1', type=int, default=300,
                    help='before each retry the jaws are opened back to this (300 = wide open)')
    ap.add_argument('--close-retries', type=int, default=3,
                    help='probe again after an empty close, descending --retry-id5 each time')
    ap.add_argument('--retry-id5', type=int, default=40, help='how much to descend between close attempts')
    ap.add_argument('--close-mode', choices=('grab', 'single'), default='grab',
                    help='grab = step until the jaws stall (default); single = old one-shot open')
    args = ap.parse_args()
    if args.hint is None:
        args.hint = args.guards == 'minimal'      # collection gets the hint, validation not
    if args.guards == 'minimal':
        # Collection: the human decides when it is close enough. Nothing but the mechanical
        # servo envelope may interfere (2026-11-15 request).
        args.z_min_mm = 0
        args.depth_stall_abort = 0
        args.close_retries = 0
        args.min_approach = 0
        args.close_fix = False
        args.path_fix = False
        args.servo = False
    # Every attribute the code touches must exist: --id5-floor and --place-lower-mm were both
    # referenced before being registered, and both only failed after the arm had started
    # moving (2026-11-14). Fail here instead, before anything moves.
    missing = [a for a in REQUIRED_ARGS if not hasattr(args, a)]
    if missing:
        raise SystemExit('argparse 缺少参数: ' + ', '.join('--' + m.replace('_', '-') for m in missing))
    args.close_fix_done = False            # set once the pre-close correction has run
    args.servo_done = False                # set once the image closed loop has run

    if args.policy == 'local':
        if args.model is None:
            raise SystemExit('--model is required with --policy local')
        model, blob = load(args.model)
        print(f'模型 {args.model}（epoch {blob["epoch"]}）')
    else:
        sys.path.insert(0, str(ROOT / '.pydeps'))
        sys.path.insert(0, str(ROOT / 'sla_integration'))
        from openpi_client.websocket_client_policy import WebsocketClientPolicy
        host, _, port = args.server.partition(':')
        print(f'连接云端策略 {args.server} …', flush=True)
        probe = socket.socket(); probe.settimeout(3)
        if probe.connect_ex((host, int(port))) != 0:
            raise SystemExit(f'!! 连不上 {args.server}：隧道没开。先跑 ./scripts/tunnel.sh')
        probe.close()
        t0 = time.time()
        remote = open_remote(host, port)
        print(f'远程策略 {args.server}（连接 {time.time() - t0:.2f}s）')
        # 预热：第一次推理带着 XLA 编译，形状对不上时会花 20-30 s（2026-11-25 实测 26.7 s）。
        # 先用同形状的黑图跑一遍，把这笔一次性开销放在正式动作之前。
        try:
            _w = time.time()
            remote.infer({'images': {'cam_high': np.zeros((480, 848, 3), np.uint8),
                                     'cam_left_wrist': np.zeros((400, 640, 3), np.uint8),
                                     'cam_right_wrist': np.zeros((400, 640, 3), np.uint8)},
                          'joint_state': np.zeros(6, np.float32), 'prompt': 'warmup'})
            print(f'   预热完成 {time.time() - _w:.1f}s')
        except Exception as exc:                      # noqa: BLE001
            print(f'   预热失败（不影响后续）：{type(exc).__name__}')
        # Which checkpoint is this? serve_ours4.sh writes data/served_model.txt; the server's
        # /health does not expose it, and result.json used to say model=None for every remote
        # run, which made cross-version comparison impossible.
        try:
            args.served_model = (ROOT / 'data/served_model.txt').read_text().split('\t')[0].strip()
        except OSError:
            args.served_model = ''
        if args.served_model:
            print(f'   服务模型 {args.served_model}', flush=True)
        model = blob = None
    if not args.dry_run and close_fit_pose(400.0, 200.0) is None:
        raise SystemExit('!! data/close_pose_fit.json 读不出来（损坏或不是 JSON）—— '
                         '闭爪校正会静默失效，先修好再跑')
    run_dir = OUT / f'v2_{time.strftime("%Y%m%d_%H%M%S")}'
    (run_dir / 'frames').mkdir(parents=True)
    log = (run_dir / 'steps.jsonl').open('a')
    console = (run_dir / 'console.log').open('a', buffering=1)
    real_stdout = sys.stdout
    sys.stdout = _Tee(real_stdout, console)      # every print also lands in console.log
    print(f'输出 {run_dir}  dry_run={args.dry_run}')
    dag = DaggerLog(ROOT / 'data/collect' / time.strftime('%Y%m%d'), args.object, args.prompt,
                    'dagger') if args.dagger and not args.dry_run else None
    if dag:
        print(f'DAgger 记录：{dag.dir}')

    auto, outcome, still, depth_stalls = False, 'max_steps', 0, 0
    last_depth = None
    result_id1, close_info, close_axes = None, None, None
    def _dump_on_crash(exc_type, exc, tb):
        try:
            rj = run_dir / 'result.json'
            if not rj.exists():
                rj.write_text(json.dumps({'outcome': 'aborted', 'object': args.object,
                                          'error': f'{exc_type.__name__}: {exc}'[:300]},
                                         ensure_ascii=False, indent=1))
                print(f'!! 异常中断，已写 {rj}', flush=True)
        finally:
            sys.__excepthook__(exc_type, exc, tb)

    sys.excepthook = _dump_on_crash
    with StepChannel() as channel:
        if not args.no_home and not args.dry_run:
            print(f'回 HOME {HOME}', flush=True)
            # A gripper parked fully closed blocks the reset (2026-11-13 10:45: ID1 624, ID4/ID5
            # stuck, next runs started 6 cm off). Open the jaws first, then verify HOME.
            t_home = time.time()
            channel.call({'cmd': 'open', 'to': int(HOME['1']), 'tolerance': 16})
            check = home_fast(channel, tol=20, attempts=2)
            print(f'   HOME {time.time() - t_home:.1f}s', flush=True)
            if check is None:
                raise SystemExit('!! 总线静默，中止')
            if check:
                off = {k: int(check[k]) - int(HOME[k]) for k in ('3', '4', '5')
                       if abs(int(check[k]) - int(HOME[k])) > 40}
                if off:
                    if args.guards == 'minimal':
                        print(f'    （提示：HOME 偏差 {off}，继续；你看着点）', flush=True)
                    else:
                        print(f'    !! HOME 没到位 {off}（可能卡住或负载太大）：先手动回位再跑',
                              flush=True)
                        raise SystemExit('!! 起始位形不对，中止')
        if args.start_shift:
            shift = {}
            for part in args.start_shift.split(','):
                kk, vv = part.split(':')
                shift[kk.strip()] = int(vv)
            cur = {k: int(v) for k, v in (read_axes(channel)[0] or HOME).items()}
            tgt = {k: cur[k] + shift[k] for k in shift}
            print(f'   起步偏移 {shift} → {tgt}（原 {({k: cur[k] for k in shift})}）', flush=True)
            move_to(channel, tgt, chunk=20)
        axes, why = read_axes(channel)
        if axes is None:
            raise SystemExit(f'!! 读不到位形：{why}')
        f = channel.call({'cmd': 'features'})
        if f.get('u') is None:
            shot = grab(channel, run_dir / 'frames' / 'start.jpg')
            st = object_stats(shot, args.servo_color, args.servo_hsv, args.servo_min_area)
            if st is not None:
                f = {'u': st[0], 'v': st[1], 'w': st[2]}
                print(f'（服务器检测没找到物体，改用颜色分割：u {st[0]:.0f} v {st[1]:.0f} w {st[2]}）')
        uv = (f.get('u'), f.get('v'))
        print(f'起点位形 {axes}  物体 u={None if uv[0] is None else round(uv[0])} '
              f'v={None if uv[1] is None else round(uv[1])} w={f.get("w")}')
        # Where this placement sits on the 3x3 table and how many episodes the cell still needs
        if uv[0] is not None and uv[1] is not None:
            try:
                sys.path.insert(0, str(HERE))
                import coverage_report as CR
                note = CR.placement_note(args.object, uv[0], uv[1])
                if note:
                    print('   ' + note, flush=True)
            except Exception:                                  # noqa: BLE001 - display only
                pass
        if f.get('u') is None and not args.skip_detect:
            raise SystemExit('!! 视野里没有木块，先摆好再跑（OOD 物体加 --skip-detect）')
        # Object width at HOME. The range comes from the object profile when it has one,
        # otherwise from the orange demos (p5 81 / p95 117). A width a couple of pixels
        # outside the band is measurement noise (blob clipped by a fingertip), not a bad
        # placement: warn only past 15% of the band, and never block.
        if f.get('w') and not args.dry_run and args.guards == 'full':
            ww = float(f['w'])
            lo, hi = 81.0, 117.0
            try:
                prof = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(args.object) or {}
                if prof.get('w_range'):
                    lo, hi = float(prof['w_range'][0]), float(prof['w_range'][1])
            except (OSError, ValueError):
                pass
            if ww < lo * 0.85 or ww > hi * 1.15:
                print(f'!! 物体看起来比示范更远/更近（w {ww:.0f}，该物体 {lo:.0f}-{hi:.0f}）：'
                      f'拟合会偏，建议往里/往外挪 3-5 cm 再跑', flush=True)
        # The demonstrations only cover u 106-580 / v 74-383 (data/calib_reach/law.json).
        # Outside it the wrist view no longer matches what the policy was trained on: on
        # 2026-11-12 the orange sat at v=61 and the model closed at ID5 480, 15 cm short.
        try:
            law = json.loads((ROOT / 'data/calib_reach/law.json').read_text())
            (u0, u1), (v0, v1) = law['u_range'], law['v_range']
            if f.get('u') is not None:
                uu, vv = float(f['u']), float(f.get('v') or 0)
                if not (u0 <= uu <= u1 and v0 <= vv <= v1):
                    print(f'!! 物体在标定范围外（u {uu:.0f} v {vv:.0f}，示范只有 u {u0:.0f}-{u1:.0f} '
                          f'v {v0:.0f}-{v1:.0f}）：模型没见过这个深度，很容易提前闭爪。'
                          f'往里挪 5-8 cm 再跑。')
        except (OSError, ValueError, KeyError):
            pass
        (run_dir / 'start.json').write_text(json.dumps({'axes': axes, 'u': f.get('u'), 'v': f.get('v'),
                                                        'w': f.get('w')}))
        start_id5 = int(axes['5'])
        start_uv = (f.get('u'), f.get('v'))
        obj_top_mm = obj_line = None
        if args.tip_height_log:
            try:
                import tip_height as _th
                obj_top_mm, obj_line = _th.measure_from_ros()
                if obj_top_mm is None:
                    print('    指尖高度记录：物体顶面没测到（被挡/相机没起），本集只记关节预测值',
                          flush=True)
                else:
                    print(f'    指尖高度记录：物体顶面离桌面 {obj_top_mm:.1f} mm'
                          f'（桌面线 a={obj_line[0]:.3f} b={obj_line[1]:.3f}）', flush=True)
            except Exception as exc:                     # never let logging break a run
                print(f'    指尖高度记录：初始化失败（{exc}），跳过', flush=True)
        try:
            _law = json.loads((ROOT / 'data/calib_reach/law.json').read_text())
            law_bounds = (tuple(_law['u_range']), tuple(_law['v_range']))
        except (OSError, ValueError, KeyError):
            law_bounds = ((0, 1e9), (0, 1e9))     # no calibration file: do not block
        start_id6 = float(axes['6'])
        tip_logged = False
        tip_h_at_close = None
        # 第 7 维 state：物体高度。优先用命令行给的，其次开局用 D435i 测一次，最后查表兜底。
        obj_h_mm, obj_h_src = None, 'none'
        if args.object_height_mm is not None:
            obj_h_mm, obj_h_src = float(args.object_height_mm), 'cli'
        else:
            try:
                import tip_height as _th
                _h, _line = _th.measure_from_ros()
                if _h is not None:
                    obj_h_mm, obj_h_src = float(_h), 'd435i'
            except Exception:
                pass
        if obj_h_mm is None:
            try:
                _d = json.loads((ROOT / 'data/object_heights.json').read_text())
                obj_h_mm = float(_d['heights'].get(args.object, _d.get('default_mm', 30)))
                obj_h_src = 'table'
            except Exception:
                obj_h_mm, obj_h_src = 30.0, 'fallback'
        print(f'   物体高度 {obj_h_mm:.1f} mm（来源 {obj_h_src}）', flush=True)

        moves_done = 0
        if dag:
            home_frame = run_dir / 'frames' / 'home.jpg'
            grab(channel, home_frame)
            home_ext = grab_ext(run_dir / 'frames' / 'home_ext.jpg') if args.save_ext else None
            if home_ext is not None:
                last_ext = home_ext
            dag.snap(home_frame, axes, 'home', ext_path=home_ext)

        stall, last_cmd, servo_info, manual_mode = 0, None, {}, False
        prev_axes = None            # read before the loop so the first watchdog check is safe
        approach_attempts = 0
        blender = (ChunkBlender(args.blend_tau, max_age=args.blend)
                   if args.blend > 0 else None)
        pend = {k: 0.0 for k in ('2', '3', '4', '5', '6')}
        zero_stalls = 0
        close_ref = None
        pend_steps = {k: 0 for k in ('2', '3', '4', '5', '6')}
        last_ext = None
        for step in range(args.steps):
            axes, why = read_axes(channel)
            if axes is None:
                outcome = 'bus_silent'; print(f'!! 总线静默：{why}'); break
            # Table watchdog: compare this read with the pose before the PREVIOUS move. The
            # first version snapshot the pose after reading it, so d_act was always 0 and the
            # arm aborted mid-air on step 1 (2026-11-12 13:27).
            if last_cmd is not None and prev_axes is not None:
                d_act = max(abs(int(axes[k]) - int(prev_axes[k])) for k in ('3', '4', '5'))
                # Only near the table is a stall suspicious: at HOME a dead ID5 (2026-11-12
                # 13:27 moved 0 on a 48-pulse command) is a servo/load issue, not contact.
                near_table = int(axes['5']) < 480
                # 阈值 25 → 45：单轴命令常常是 12-16 pulse（正好在死区 12-15 附近），
                # 这种"命令 28 只动 2"是死区/负载，不是顶到东西。2026-12-01 14:08 在
                # 指尖离桌 41 mm（FK 实测）的地方被误判成"压到桌面"，白抬了一次。
                stall = stall + 1 if (last_cmd > 45 and d_act < 8 and near_table) else 0
                if last_cmd > 45 and d_act < 8 and not near_table:
                    print(f'    （ID5 {axes["5"]} 还很高，命令 {last_cmd:.0f} 没动：疑似舵机没响应，继续）',
                          flush=True)
                if stall >= 2:
                    if args.guards == 'minimal':
                        print(f'    （提示：连续两步命令 {last_cmd:.0f} pulse 但只动了 {d_act}，'
                              f'像是顶住东西了）', flush=True)
                        stall = 0
                    else:
                        print(f'    !! 连续两步命令 {last_cmd:.0f} pulse 但只动了 {d_act} —— '
                              f'夹爪压到桌面/物体了，先抬起 25 mm（不硬怼）', flush=True)
                        lift_vertical(channel, axes, 25, 2)
                        stall = 0
                        if ask('   抬起后：回车=继续这一集（本步不再下探）/ q=结束 > ') == 'q':
                            outcome = 'table_stall'
                            break
            prev_axes = dict(axes)
            frame = run_dir / 'frames' / f'{step:02d}.jpg'
            image = grab(channel, frame)
            ext, ext_reused = None, False
            want_ext = args.save_ext or (args.ext_policy != 'wrist' and args.policy == 'remote')
            if want_ext:
                ext_target = (run_dir / 'frames' / f'{step:02d}_ext.jpg'
                              if args.save_ext else EXT_TMP)
                depth_target = (run_dir / 'frames' / f'{step:02d}_depth.npz'
                                if args.save_ext else None)
                ext = grab_ext(ext_target, depth_target=depth_target)
                if ext is None and args.ext_policy == 'auto':
                    print('    !! 这一集没有外部视角（cam_high 是黑槽）：结果与带 D435i 的集不可比',
                          flush=True)
                if ext is None and last_ext is not None:
                    ext, ext_reused = last_ext, True      # static camera: reuse is harmless
                    print(f'    （外部相机这次没出图，沿用上一步的外部帧）', flush=True)
                elif ext is None and step == 0:
                    print('    !! 外部相机没出图（驱动没起 / ROS_DOMAIN_ID 不对），本集只存腕部视角',
                          flush=True)
                elif ext is not None:
                    last_ext = ext
                if depth_target is not None and Path(depth_target).exists():
                    enc_png = Path(str(depth_target).replace('.npz', '_rgb.png'))
                    if enc_png.exists():
                        from PIL import Image as _Im
                        depth_rgb = np.asarray(_Im.open(enc_png).convert('RGB'))
                        last_depth = depth_rgb
            if dag:
                dag.snap(frame, axes, f'step{step}', ext_path=ext, ext_reused=ext_reused)
            if args.policy == 'local':
                deltas = predict(model, blob, image, axes)
            else:
                # The SLA model was trained on [ID2..ID6, ID1]/1000 (see to_lerobot.py ORDER)
                # and returns ABSOLUTE poses for the next 50 steps.
                wrist_rgb = np.asarray(image.convert('RGB'))
                if args.ext_policy == 'wrist':
                    high_rgb = wrist_rgb                       # old behaviour (ours3 and older)
                elif ext is not None:
                    high_rgb = np.asarray(Image.open(ext).convert('RGB'))
                elif args.ext_policy == 'auto':
                    high_rgb = np.zeros((480, 848, 3), np.uint8)   # trained as "missing slot"
                else:
                    high_rgb = wrist_rgb
                slot3 = wrist_rgb
                if args.depth_slot == 'depth':
                    slot3 = last_depth if last_depth is not None else wrist_rgb
                elif args.depth_slot == 'auto' and last_depth is not None:
                    slot3 = last_depth
                obs = {
                    'images': {'cam_high': high_rgb,
                               'cam_left_wrist': wrist_rgb,
                               'cam_right_wrist': slot3},
                    'joint_state': np.array([float(axes[k]) / 1000.0 for k in REMOTE_ORDER]
                                            + [float(obj_h_mm) / 100.0], np.float32),
                    'prompt': args.prompt,
                }
                t_inf = time.time()
                # A sleeping laptop or a dropped tunnel kills the websocket mid-run
                # (2026-11-13 00:46: keepalive ping timeout, traceback, arm left in place).
                # Reconnect once, then give up cleanly after lifting the arm away.
                for attempt in range(6):
                    try:
                        draws = [np.asarray(remote.infer(obs)['actions'], dtype=np.float64) * 1000.0
                                 for _ in range(max(1, args.samples))]
                        break
                    except Exception as exc:                      # noqa: BLE001
                        print(f'    !! 推理连接中断：{type(exc).__name__}: {str(exc)[:120]}', flush=True)
                        if attempt == 5:
                            # Do not throw the episode away: drop to manual mode and let the
                            # operator finish it with 3=/4=/5= (2026-11-15 04:00)
                            print('    !! 多次重连失败，转入手动模式：用 3= 4= 5= 继续，c 闭爪，q 结束',
                                  flush=True)
                            manual_mode = True
                            draws = None
                            break
                        wait = (1, 2, 3, 5, 5)[min(attempt, 4)]
                        print(f'       重连 {attempt + 1}/5…  等 {wait}s', flush=True)
                        time.sleep(wait)
                        try:
                            remote = open_remote(host, port)
                            print('       重连成功', flush=True)
                        except Exception as exc2:                 # noqa: BLE001
                            # Do NOT drop to manual mode here: one failed reconnect used to end
                            # the episode in manual mode, whose "no model move" is an all-zero
                            # plan - the arm then sits still for the whole run and it looks like
                            # "the model cannot move" (2026-11-21 05:48, 4 steps of all zeros).
                            print(f'       重连失败：{type(exc2).__name__}（继续重试）', flush=True)
                            continue
                if draws is None and not manual_mode:
                    break
                if manual_mode:
                    if step == 0 or not getattr(args, 'manual_warned', False):
                        print('    ** 手动模式：模型不再输出，机械臂不会自己动。'
                              '用 3= 4= 5= 输入目标，c 闭爪，q 结束', flush=True)
                        args.manual_warned = True
                    deltas = np.zeros((1, len(AXES)), np.float64)   # no model move
                else:
                    if len(draws) > 1:
                        act = np.median(np.stack(draws), axis=0)    # per (horizon, axis) median
                        spread = float(np.abs(np.stack(draws) - act).max())
                    else:
                        act = draws[0]
                        spread = 0.0
                    deltas = np.zeros((act.shape[0], len(AXES)), np.float64)
                    for i, k in enumerate(REMOTE_ORDER):
                        deltas[:, AXES.index(k)] = act[:, i] - float(axes[k])
                    print(f'    远程推理 {time.time() - t_inf:.2f}s'
                          f'{f"  ×{args.samples} 采样，最大偏离中位 {spread:.0f} pulse" if args.samples > 1 else ""}',
                          flush=True)
                    # A reply identical to the current pose is a symptom, not a decision
                    if np.all(np.abs(deltas[0]) < 1e-6):
                        zero_stalls += 1
                        print(f'    !! 模型返回与当前位形完全相同（Δ 全 0，第 {zero_stalls} 次）：'
                              f'通常是输入/连接异常，不是策略“想停”', flush=True)
                        if zero_stalls >= 2:
                            print('       重建策略连接后重试…', flush=True)
                            try:
                                remote = open_remote(host, port)
                            except Exception as exc3:             # noqa: BLE001
                                print(f'       重连失败 {type(exc3).__name__}', flush=True)
                        # still silent after the reconnect: drive towards the demonstrated
                        # close pose so the episode is not lost (logged, not silent)
                        near_close = False
                        if close_ref:
                            near_close = max(abs(int(axes[a]) - int(close_ref[a]))
                                             for a in ('3', '4', '5')) < 40
                        if zero_stalls >= 6 and not close_ref:
                            print('    !! 模型连续 6 次返回全 0 且没有参考位形可用：'
                                  '这集救不回来，停止（不是策略想停）', flush=True)
                            outcome = 'model_silent'
                            break
                        if zero_stalls >= 3 and close_ref and not near_close \
                                and start_id5 - int(axes['5']) >= args.min_approach:
                            rescue = {a: float(np.clip(close_ref[a] - axes[a], -CAP[a], CAP[a]))
                                      for a in close_ref}
                            if max(abs(v) for v in rescue.values()) >= 1:
                                print('       → 模型连续空转，改用『参考位形』走一步：'
                                      + ' '.join(f'Δ{a}={rescue[a]:+.0f}' for a in ('3', '4', '5')),
                                      flush=True)
                                deltas = np.zeros((1, len(AXES)), np.float64)
                                for j, a in enumerate(AXES):
                                    if a in rescue:
                                        deltas[0, j] = rescue[a]
                    else:
                        zero_stalls = 0
            k = min(args.chunk, len(deltas))
            i1 = AXES.index('1')
            # v3 model learned to close in many small steps (ID1 +15 to +70 per step) instead
            # of one big +200. So we look at the current ID1 value, not just the delta.
            # If ID1 > 470 (halfway to fully closed 560), treat the next step as a close.
            closing = [j for j in range(k) if deltas[j][i1] > 100]
            if closing:
                k = closing[0] + 1
            if blender is not None and not manual_mode:
                blender.add(step, axes, deltas)
                blended = blender.target(step + k - 1)
                if blended is not None:
                    raw = np.array([float(axes[a]) for a in AXES]) + deltas[:k].sum(0)
                    diff = float(np.abs(blended - raw).max())
                    if diff >= 5:
                        print(f'    混合 {len(blender.acc)} 个时刻的预测，最大修正 {diff:.0f} pulse',
                              flush=True)
                    # go to the blended pose for the last step we are about to execute
                    total = blended - np.array([float(axes[a]) for a in AXES])
                else:
                    total = deltas[:k].sum(0)
            else:
                total = deltas[:k].sum(0)
            move = {a: max(-CAP[a], min(CAP[a], float(total[i]))) for i, a in enumerate(AXES)}
            move['5'] = max(-args.id5_step, min(args.id5_step, move['5']))
            # Pose-based height guard: raise ID5 until the predicted tool point clears the floor.
            # Clamp the small axes BEFORE the height guard, otherwise the guard checks a pose
            # the arm will never reach (2026-11-18 11:25: ID3 307 pressed the wrist onto the
            # table; the guard only lifted ID5 and the tip stayed at z 4 mm).
            move['3'] = max(-args.id3_step, min(args.id3_step, move['3']))
            bounds3 = id3_bounds(args.object) if args.id3_clamp else None
            if bounds3:
                want3 = int(axes['3']) + int(round(move['3']))
                clipped3 = max(bounds3[0], min(bounds3[1], want3))
                if clipped3 != want3:
                    print(f'    !! ID3 {want3} 超出示范范围 {bounds3[0]}-{bounds3[1]} → 截到 {clipped3}',
                          flush=True)
                    move['3'] = clipped3 - int(axes['3'])
            if args.z_min_mm > 0:
                def _z(mv):
                    pred = {k: int(axes[k]) + int(round(mv.get(k, 0.0))) for k in ('2', '3', '4', '5', '6')}
                    return K.fk({**axes, **pred})[2] * 1000.0

                z_first = _z(move)
                if z_first < args.z_min_mm:
                    for _ in range(12):                       # first lever: lift ID5
                        move['5'] += 10
                        if _z(move) >= args.z_min_mm:
                            break
                    print(f'    !! 预测指尖 z {z_first:.0f} mm 低于 {args.z_min_mm} mm → 抬高 ID5', flush=True)
                if _z(move) < args.z_min_mm:
                    for _ in range(8):                        # second lever: unpress the wrist
                        move['3'] = max(-args.id3_step, move['3'] - 10)
                        if _z(move) >= args.z_min_mm:
                            break
                    print(f'    !! 抬高 ID5 仍不够 → 回抬 ID3 到 {int(axes["3"]) + int(move["3"])}'
                          f'（指尖 z {_z(move):.0f} mm）', flush=True)
                if _z(move) < args.z_min_mm:
                    print('    !! 两个方向都压不住，取消该步（不向桌面走）', flush=True)
                    move = {a: 0.0 for a in AXES}
            # Lateral pre-alignment (2026-11-12 10:03): the policy rotates ID6 only +5..+17 per
            # step and arrives 20-33 pulses short, so the left finger rubs the object on the
            # way down. Shape ID6 along the descent: at descent progress p the expected value
            # is start + p * (fit_close - start). Only ID6 (lateral) is touched.
            if (args.path_fix and not args.dry_run and start_uv[0] is not None
                    and not args.close_fix_done and step > 0):
                ft = close_fit_pose(float(start_uv[0]), float(start_uv[1]))
                if ft:
                    span = max(1.0, start_id5 - ft['ID5'])
                    prog = max(0.0, min(1.0, (start_id5 - float(axes['5'])) / span))
                    want6 = start_id6 + prog * (ft['ID6'] - start_id6)
                    err6 = want6 - float(axes['6'])
                    if abs(err6) > 10:
                        bump = max(-20.0, min(20.0, err6))
                        move['6'] = max(-45.0, min(45.0, move['6'] + bump))
                        print(f'    横向预对齐 ID6 {axes["6"]} → {want6:.0f}（进度 {prog:.0%}，补 {bump:+.0f}）',
                              flush=True)
            # Hard Z guard from the measured table plane (2026-11-14). FK is the robot's own
            # kinematics, so this survives a shifted/greased base, unlike the old ID5 floor.
            pred = {k: int(axes[k]) + int(round(move[k])) for k in ('2', '3', '4', '5', '6')}
            px, py, pz = K.fk({**axes, **pred})[:3]
            tz = table_z(px, py)
            if tz is not None and pz < tz:
                lift = min(60.0, (tz - pz) * 1000.0)        # ~1 pulse per mm near the table
                move = dict(move)
                move['5'] = move.get('5', 0.0) + max(12.0, lift)
                print(f'    !! 预测指尖 z {pz*1000:.0f} mm 低于桌面 {tz*1000:.0f} mm —— '
                      f'拒绝下压，改为抬起 {move["5"]:.0f}', flush=True)
            last_cmd = max(abs(move[k]) for k in ('3', '4', '5'))
            # wants_close: either the model predicts a big delta, or ID1 is already past 470
            wants_close = False      # computed below; read earlier by the close-fix branch
            near_object = int(axes['5']) < 360 and int(axes['4']) < 700
            # Look at the WHOLE plan, not just the chunk we execute: the model usually puts the
            # close 3-6 steps into its horizon (2026-11-19 10:03: Δ1 +51 at plan[3], +236 at
            # plan[4]). Scanning only steps 0-1 never sees it, so the arm kept descending and
            # the close eventually fired by accumulation - 24 mm below the model's own close
            # pose (z 24 in the plan, 9.5 in reality).
            j_close = next((j for j in range(len(deltas)) if deltas[j][i1] > 30), None)
            approach_close = False
            plan_done = False
            if args.close_fix_done and wants_close:
                print('    （已校正过位形，本步直接闭爪，不再和校正前的计划位形比）', flush=True)
            elif j_close is not None and 1 <= j_close <= args.close_lookahead:
                # Close from the pose BEFORE the plan starts closing (that is where every
                # demonstration closes: the recorded close frame is the last one with open jaws).
                j_close = max(0, j_close - 1)
                axis0 = {a: float(axes[a]) for a in AXES}
                close_pose = {a: axis0[a] + float(deltas[j_close][AXES.index(a)]) for a in AXES}
                zc = K.fk(close_pose)[2] * 1000.0
                tp_ref = close_toolpoint(args.object, float(start_uv[0]), float(start_uv[1])) \
                    if start_uv and start_uv[0] is not None else None
                if tp_ref and zc < tp_ref[1] - 12:
                    print(f'    !! 计划的闭爪高度 z {zc:.0f} mm 比示范 {tp_ref[1]:.0f} mm 低 '
                          f'{tp_ref[1] - zc:.0f} mm —— 这集风险高（可能夹边/压桌）', flush=True)
                if 15.0 <= zc <= 42.0 and start_id5 - int(axes['5']) >= args.min_approach:
                    # Policy B: walk the model's OWN waypoints (plan[1]..plan[j_close]) and then
                    # close. No re-inference in between, so the pose the model chose is the pose we
                    # close at. Re-planning every step made each new plan put the close 3-6 steps
                    # ahead again; the arm never got there and closed 15-25 mm low.
                    if j_close == 0:
                        # plan[0] already closes: there is no path to walk. Closing now is the
                        # model's intent, but say so instead of "walked 0 steps, arrived".
                        print(f'    → 计划显示当前步就闭爪（计划位形指尖 z {zc:.0f} mm）', flush=True)
                    else:
                        print(f'    → 按计划走 {j_close} 步到闭爪位形（指尖 z {zc:.0f} mm），'
                              f'中途不重规划', flush=True)
                    ok = True
                    plan_cmd_max = 0        # what the plan-walk actually commanded
                    cur = {k: int(axes[k]) for k in AXES}
                    for step_b in range(1, j_close + 1):
                        wp = {}
                        for a in AXES:
                            if a == '1':
                                continue
                            want = axis0[a] + float(deltas[step_b][AXES.index(a)])
                            lo, hi = ENVELOPE[a]
                            wp[a] = int(round(max(lo, min(hi, want))))
                        before = {k: int(v) for k, v in cur.items()}
                        plan_cmd_max = max(plan_cmd_max,
                                           max(abs(wp[k] - before[k]) for k in wp))
                        if not args.dry_run:
                            try:
                                move_to(channel, wp, chunk=20, sink=None)
                            except Exception as exc_b:            # noqa: BLE001
                                print(f'    !! 走计划路径时通道异常：{type(exc_b).__name__}，'
                                      f'放弃这次闭爪', flush=True)
                                ok = False
                                break
                            now_, _ = read_axes(channel, quiet=True)
                            if now_ is None:
                                ok = False
                                break
                            cur = {k: int(now_[k]) for k in AXES}
                            want_p = sum(abs(wp[k] - before[k]) for k in wp)
                            got_p = sum(abs(cur[k] - before[k]) for k in wp)
                            # A shortfall is usually servo sag / dead band under load, not a
                            # collision: 226 commanded, 188 delivered is normal. Retry the same
                            # waypoint (move_to already enlarges the step) instead of aborting the
                            # close, which made the arm re-plan and step backwards and cost time
                            # (2026-11-22 operator: "I treat this as bus silence / not enough
                            # impulse, I retry or push harder").
                            tries = 0
                            while (want_p > 40 and got_p < want_p * 0.6 and tries < 2
                                   and not args.dry_run):
                                tries += 1
                                print(f'       第 {step_b} 段冲量不足（想动 {want_p}，实际 {got_p}），'
                                      f'重试 {tries}/2', flush=True)
                                move_to(channel, wp, chunk=20, sink=None)
                                now_, _ = read_axes(channel, quiet=True)
                                if now_ is None:
                                    break
                                cur = {k: int(now_[k]) for k in AXES}
                                got_p = sum(abs(cur[k] - before[k]) for k in wp)
                            if want_p > 40 and got_p < want_p * 0.5:
                                print(f'    !! 计划路径第 {step_b} 段只走了 {got_p}/{want_p} '
                                      f'（<50%），中止闭爪', flush=True)
                                ok = False
                                break
                            axes = cur
                    if ok:
                        plan_done = approach_close = True
                        move = {a: 0.0 for a in AXES}          # already walked it; do not re-move
                        # The stall watchdog compares last_cmd with the observed motion; leaving
                        # the model's chunk command here made it see "commanded 41, moved 5" and
                        # lift on a perfectly fine pose (2026-11-21 08:35, two false positives).
                        last_cmd = float(plan_cmd_max)
                        z_now = K.fk({k: float(axes[k]) for k in AXES})[2] * 1000.0
                        print(f'       到位检查：按计划到达，指尖 z {z_now:.0f} mm', flush=True)
                    else:
                        move = {a: 0.0 for a in AXES}
                        approach_close = False
            wants_close = (move['1'] > 100
                           or (int(axes['1']) > 470 and move['1'] > 5)
                           or (near_object and move['1'] > 30)
                           or approach_close)
            # Never close before the hand has actually approached the object. A relative rule,
            # not an absolute depth: 2026-11-09 04:47 the model asked to close at ID5 595
            # (= HOME) and the whole run closed in mid-air.
            approached = start_id5 - int(axes['5'])
            if wants_close and approached < args.min_approach:
                wants_close = False
                move['1'] = 0
                move['5'] = -min(80, max(40, args.min_approach - approached))
                print(f'    !! 还没下探（start ID5 {start_id5} → {axes["5"]}），先降 {move["5"]:.0f} 再闭',
                      flush=True)
            # The model closes the jaws gradually (ID1 +40..+80 per step). On 2026-11-12 14:09
            # it did that while ID5 was still 356 (7 cm high) and the arm then "corrected" with
            # the jaws already shut. Defer the jaw and run the correction first whenever the
            # pose is still far from the grasp configuration.
            if move['1'] > 20 and start_uv[0] is not None and approached >= args.min_approach:
                ft0 = close_fit_pose(float(start_uv[0]), float(start_uv[1]), args.close_id5_offset, args.object)
                if ft0 and (axes['4'] - ft0['ID4'] > 40 or axes['5'] - ft0['ID5'] > 40):
                    if args.close_fix:
                        print(f'    （模型想闭爪，但 ID4 还差 {axes["4"] - ft0["ID4"]:+.0f}、'
                              f'ID5 还差 {axes["5"] - ft0["ID5"]:+.0f}，先校正再闭）', flush=True)
                        wants_close = True
                    elif args.guards == 'minimal':
                        # collection: the operator decides when to close, so a spurious jaw
                        # command gets dropped instead of triggering the correction
                        print('    （模型想闭爪但还没到位：采集模式下忽略这次闭爪，继续接近）',
                              flush=True)
                        wants_close = False
                    # validation (guards=full): keep wants_close as the model asked -- 2026-11-16
                    # the message appeared in a validation run and suppressed every close
                    move['1'] = 0
            # A u/v outside the demonstrated box makes the quadratic fit extrapolate: on
            # 2026-11-13 10:45 an out-of-frame object (u 52) produced target ID5 190 and the
            # arm ground into the table. Refuse instead of guessing.
            # Only the joint fit cares about the calibrated box. During collection the fit is
            # switched off (--no-close-fix), so this guard must not abort the episode: it threw
            # away a good block grasp on 2026-11-15 00:19.
            if wants_close and start_uv[0] is not None and args.close_fix:
                (u0f, u1f), (v0f, v1f) = law_bounds
                if not (u0f <= float(start_uv[0]) <= u1f and v0f <= float(start_uv[1] or 0) <= v1f):
                    print('    !! 物体在标定范围外，拟合会外推（上次就是这样怼桌的）—— '
                          '不闭爪，抬起退出，重新摆位', flush=True)
                    lift_vertical(channel, read_axes(channel)[0] or {}, 30, 2)
                    outcome = 'out_of_frame'
                    break
            # Pre-close correction: the policy stops ~13 cm short in X (ID4 733-749 vs the
            # demonstrated 607-614) and 5-8 cm high (ID5 341-368 vs 285-291), so the jaws
            # close behind/above the object. Nudge ID3/ID4/ID5 to the demonstrated close
            # pose for this u/v, then let the normal close path run.
            if wants_close and args.close_fix and not args.dry_run and not args.close_fix_done:
                # Use the u/v measured at HOME: that is what the fit was trained on, and at
                # close the gripper partly covers the object so live u/v is unreliable.
                uu, vv = start_uv if start_uv[0] is not None else (None, None)
                tgt = (close_fit_pose(float(uu), float(vv), args.close_id5_offset, args.object)
                       if uu is not None else None)
                if tgt:
                    print('    闭爪前校正：当前 ID3 %.0f ID4 %.0f ID5 %.0f → 示范位形 ID3 %.0f ID4 %.0f ID5 %.0f'
                          % (axes['3'], axes['4'], axes['5'], tgt['ID3'], tgt['ID4'], tgt['ID5']), flush=True)
                    # Staged joint moves with a clearance lift: going straight to the target in
                    # joint space swept the tool through the table (2026-11-12 10:26), while the
                    # Cartesian IK pitched the wrist to ID3 98 where the fit asked 120
                    # (2026-11-13 12:52). Raise, rotate, move sideways, extend, then lower.
                    cur, _ = read_axes(channel)
                    if cur is not None:
                        def go(targets, tag):
                            move_to(channel, targets, chunk=20)
                            now_, _ = read_axes(channel, quiet=True)
                            got = {k: int(now_[k]) for k in targets} if now_ else {}
                            print(f'      校正·{tag} ' + ' '.join(f'ID{k}→{int(v)}' for k, v in targets.items())
                                  + (f'  实际 ' + ' '.join(f'{k}={got.get(k)}' for k in targets) if got else ''),
                                  flush=True)

                        steps = []
                        if tgt['ID4'] < cur['4'] - 25:            # extending forward
                            steps.append(({'5': min(ID5_LIFT_CAP, float(cur['5']) + 35)}, '先抬起'))
                        steps.append(({'3': tgt['ID3']}, '腕'))
                        steps.append(({'6': tgt['ID6']}, '横'))
                        steps.append(({'4': tgt['ID4']}, '伸'))
                        steps.append(({'5': tgt['ID5']}, '降'))
                        for n_fix, (targets, tag) in enumerate(steps, 1):
                            go(targets, tag)
                            if dag:      # record each sub-move: a single 144-pulse jump teaches
                                         # the model a jumpy single step (2026-11-14 05:42)
                                now_p, _ = read_axes(channel, quiet=True)
                                if now_p is not None:
                                    fx = run_dir / 'frames' / f'fix{n_fix}.jpg'
                                    try:
                                        grab(channel, fx)
                                        dag.snap(fx, now_p, f'fix{n_fix}',
                                                 ext_path=grab_ext(run_dir / 'frames' / f'fix{n_fix}_ext.jpg')
                                                 if args.save_ext else None)
                                    except RuntimeError:
                                        pass
                    now, _ = read_axes(channel)
                    if now is not None:
                        axes = now
                        res = {k: int(round(now[k])) - int(round(tgt['ID' + k])) for k in ('3', '4', '5', '6')}
                        print('      校正后 ID3 %d ID4 %d ID5 %d ID6 %d（与目标差 %s）'
                              % (now['3'], now['4'], now['5'], now['6'],
                                 ' '.join(f'{k}{v:+d}' for k, v in res.items())), flush=True)
                args.close_fix_done = True
            # Image closed loop before closing (2026-11-12 10:53): the joint fit is only
            # accurate to ~2-3 cm, which is the difference between gripping and closing
            # behind the object. Servo on the orange pixel position instead: the demos close
            # with the orange at u~394 v~338 (median of 72 orange episodes, p10-p90 375-425 /
            # 310-374). Probe the 2x2 Jacobian once, then iterate.
            if wants_close and args.servo and not args.dry_run and not args.servo_done:
                args.servo_done = True

                def look():
                    local = object_uv(grab(channel, None), args.servo_color, args.servo_hsv,
                                      args.servo_min_area)
                    r = channel.call({'cmd': 'features'})
                    if local is not None:
                        return (local[0], local[1], r.get('w'))
                    return (r.get('u'), r.get('v'), r.get('w'))

                def axes_now():
                    a, _ = read_axes(channel, quiet=True)
                    return a

                def nudge(d):
                    channel.call({'cmd': 'apply', 'deltas': {k: float(v) for k, v in d.items()},
                                  'max_step': 45, 'tolerance': 10, 'duration': 0.8})
                    time.sleep(0.12)

                u0, v0, _ = look()
                a0 = axes_now()
                if u0 is None or a0 is None:
                    print('    !! 伺服跳过：找不到橘子或读不到位形', flush=True)
                else:
                    # Probe each axis separately and divide by the joint motion that ACTUALLY
                    # happened. Commanding 30 pulses and assuming 30 was why the Jacobian came
                    # out as -0.03..1.9 px/pulse between runs (dead zones + load).
                    # Probe in two tries: the ID6 move can put the object behind a finger,
                    # and losing it here used to abandon the whole servo (2026-11-12 23:59).
                    u1 = v1 = a1 = u2 = v2 = a2 = None
                    for probe_step in (40, 22):
                        nudge({'6': probe_step})
                        u1, v1, _ = look()
                        a1 = axes_now()
                        nudge({'4': -probe_step})
                        u2, v2, _ = look()
                        a2 = axes_now()
                        if None not in (u1, v1, a1, u2, v2, a2):
                            break
                        print(f'    （探测 {probe_step} pulse 时丢了目标，退回再试）', flush=True)
                        nudge({'4': probe_step})
                        nudge({'6': -probe_step})
                        u1 = v1 = a1 = u2 = v2 = a2 = None
                    if None in (u1, v1, a1, u2, v2, a2):
                        cached = {}
                        try:
                            cached = json.loads(SERVO_GAINS.read_text())
                        except (OSError, ValueError):
                            pass
                        print('    !! 伺服跳过：探测过程中丢了目标或位形 —— 这一夹没有对齐验证，'
                              '空夹风险高（可以按 q 停下重新摆位）', flush=True)
                        if cached.get('g6'):
                            print('    （上次好的增益 g6 %.2f g4 %.2f，先按它修一步再量）'
                                  % (cached['g6'], cached['g4']), flush=True)
                    else:
                        d6 = int(a1['6']) - int(a0['6'])
                        d4 = int(a2['4']) - int(a1['4'])
                        g6 = (u1 - u0) / d6 if d6 else 0.0        # px per pulse, lateral
                        g4 = (v2 - v1) / d4 if d4 else 0.0        # px per pulse, depth
                        g6 = max(0.3, min(3.0, abs(g6))) * (1 if g6 >= 0 else -1)
                        g4 = max(0.2, min(2.5, abs(g4))) * (1 if g4 >= 0 else -1)
                        servo_log = {'start': [round(u0), round(v0)],
                                     'g6': round(g6, 3), 'g4': round(g4, 3), 'probe': [d6, d4]}
                        print('    视觉伺服：起点 u %.0f v %.0f，探测 ID6 %+d→Δu %+.0f、ID4 %+d→Δv %+.0f'
                              '  (g6 %+.2f, g4 %+.2f px/pulse)'
                              % (u0, v0, d6, u1 - u0, d4, v2 - v1, g6, g4), flush=True)
                        u2, v2 = u2, v2
                        cum = np.zeros(2)
                        best = (np.hypot(u2 - args.servo_u, v2 - args.servo_v), cum.copy())
                        for it in range(8):
                            eu, ev = args.servo_u - u2, args.servo_v - v2
                            if abs(eu) <= args.servo_tol_u and abs(ev) <= args.servo_tol_v:
                                break
                            d6c = eu / g6 if g6 else 0.0
                            d4c = ev / g4 if g4 else 0.0
                            d6c = max(-35.0, min(35.0, d6c))
                            d4c = max(-35.0, min(35.0, d4c))
                            # floor: 22 pulses clears the ~15-pulse dead band, but the last
                            # few iterations need finer steps or the lateral error can never go
                            # below ~10 px (the orange only tolerates ~5 mm of lateral error).
                            floor6 = 22.0 if it < 3 else 9.0
                            floor4 = 22.0 if it < 3 else 9.0
                            if 6 < abs(d6c) < floor6:
                                d6c = floor6 * (1 if d6c > 0 else -1)
                            if 6 < abs(d4c) < floor4:
                                d4c = floor4 * (1 if d4c > 0 else -1)
                            if abs(d6c) < 6:
                                d6c = 0.0
                            if abs(d4c) < 6:
                                d4c = 0.0
                            if not d6c and not d4c:
                                break
                            sv = {k: v for k, v in (('6', d6c), ('4', d4c)) if v}
                            print('      伺服 %d/8 误差 u %+.0f v %+.0f → %s'
                                  % (it + 1, eu, ev,
                                     ' '.join(f'ID{k}{v:+.0f}' for k, v in sv.items())), flush=True)
                            before = axes_now() or a2
                            nudge(sv)
                            cum = cum + np.array([sv.get('6', 0.0), sv.get('4', 0.0)])
                            u3, v3, _ = look()
                            after = axes_now() or before
                            if u3 is None:
                                break
                            rd6 = int(after['6']) - int(before['6'])
                            rd4 = int(after['4']) - int(before['4'])
                            if abs(rd6) >= 6:
                                g6 = 0.5 * g6 + 0.5 * (u3 - u2) / rd6
                                g6 = max(0.2, min(3.0, abs(g6))) * (1 if g6 >= 0 else -1)
                            if abs(rd4) >= 6:
                                g4 = 0.5 * g4 + 0.5 * (v3 - v2) / rd4
                                g4 = max(0.2, min(2.5, abs(g4))) * (1 if g4 >= 0 else -1)
                            moved = max(abs(u3 - u2), abs(v3 - v2))
                            u2, v2 = u3, v3
                            norm = np.hypot(u2 - args.servo_u, v2 - args.servo_v)
                            if norm < best[0] - 0.5:
                                best = (norm, cum.copy())
                            if moved < 3:
                                print('      伺服不再有位移（死区/卡住），停在这里', flush=True)
                                break
                        for _ in range(2):                  # return to the best measured pose
                            cur_norm = np.hypot(u2 - args.servo_u, v2 - args.servo_v)
                            if cur_norm <= best[0] + 4:
                                break
                            back = best[1] - cum
                            print('      回到最优位形（图像误差 %.0f → %.0f px）'
                                  % (cur_norm, best[0]), flush=True)
                            nudge({'6': float(back[0]), '4': float(back[1])})
                            cum = best[1].copy()
                            got = look()
                            if got[0] is None:
                                break
                            u2, v2 = got[0], got[1]
                        print('    伺服结束 u %.0f v %.0f（目标 %.0f / %.0f，误差 %+.0f / %+.0f）'
                              % (u2, v2, args.servo_u, args.servo_v, u2 - args.servo_u, v2 - args.servo_v),
                              flush=True)
                        servo_log.update(end=[round(u2), round(v2)],
                                         err=[round(u2 - args.servo_u), round(v2 - args.servo_v)])
                        try:
                            SERVO_GAINS.write_text(json.dumps({'g6': round(float(g6), 3),
                                                               'g4': round(float(g4), 3),
                                                               'at': time.strftime('%Y-%m-%d %H:%M:%S')}))
                        except OSError:
                            pass
                        servo_info = servo_log
                        if abs(u2 - args.servo_u) > 40 or abs(v2 - args.servo_v) > 40:
                            print('    !! 伺服没能把橘子对到指尖中间（误差 u %+.0f v %+.0f）—— '
                                  '不闭爪，抬起退出，重新摆位再跑' % (u2 - args.servo_u, v2 - args.servo_v),
                                  flush=True)
                            lift_vertical(channel, read_axes(channel)[0] or {}, 30, 2)
                            outcome = 'servo_not_aligned'
                            break
                        now = axes_now()
                        if now is not None:
                            axes = now
            # Depth gate: the model may want to close while still well above the object.
            # Do not close yet - descend to the gate first (expert close median ID5 307).
            if step == 0 and max(abs(v) for k, v in move.items() if k != '1') < 25:
                print('!! 模型预测几乎不动（各轴 <25 pulse）：物体可能不在视野中央或离得太远，'
                      '先手动把夹爪移到物体上方再跑', flush=True)
            if args.hint and start_uv[0] is not None:
                try:
                    tab = json.loads(CLOSE_HINTS.read_text()).get(args.object) or []
                except (OSError, ValueError):
                    tab = []
                if tab:
                    # nearest 5 episodes in (u, v): the close pose depends strongly on v
                    # (r=0.94 on the green block), so a flat median is 2-3 cm off
                    near = sorted(tab, key=lambda r: (r[0] - start_uv[0]) ** 2
                                  + (r[1] - (start_uv[1] or 0)) ** 2)[:5]
                    med = [int(np.median(c)) for c in zip(*near)]     # u, v, ID3, ID4, ID5, ID6
                    print(f'    参考位形（最近 5 集）：ID3 {med[2]} ID4 {med[3]} ID5 {med[4]}',
                          flush=True)
                    close_ref = {'3': med[2], '4': med[3], '5': med[4]}
            print(f'[{step:02d}] 位形 ' + ' '.join(f'{a}={axes[a]}' for a in ('2', '3', '4', '5', '6', '1'))
                  + f'  执行前{k}步合计 ' + ' '.join(f'Δ{a}={move[a]:+.0f}' for a in AXES)
                  + ('  ← 模型要闭爪' if wants_close else ''), flush=True)
            row = {'step': step, 'axes_before': axes, 'frame': frame.name, 'chunk_used': k,
                   'pred': deltas.round(1).tolist(), 'move': move}

            hint = '  回车=执行  a=之后全自动  c=闭爪  q=停' + ('  或输入目标 3=200 4=560' if dag else '')
            key = '' if (auto and not wants_close) else ask(hint + ' > ')
            if key == 'a':
                auto = True
            manual = parse_targets(key) if dag else {}
            if manual and blender is not None:
                blender.clear()              # the operator overrides; drop stale predictions
            if manual:
                target = {k: int(axes[k]) for k in AXES}
                good, dropped = {}, []
                for k, v in manual.items():
                    lo, hi = ID1_RANGE if k == '1' else ENVELOPE[k]

                    if v < lo - 50 or v > hi + 50:
                        # Silently clamping 1=3350 to 655 recorded a +236 jaw jump in one step
                        # (2026-11-11 04:55). Treat out-of-range input as a typo, ignore it.
                        dropped.append(f'{k}={v}（{k} 范围 {lo}-{hi}）')
                        continue
                    good[k] = int(max(lo, min(hi, v)))
                if dropped:
                    print('    !! 超出范围，按笔误忽略：' + '，'.join(dropped), flush=True)
                manual = good
                if not manual:
                    print('    （没有有效目标，回车继续）', flush=True)
                    continue
                target.update(good)
                if args.z_min_mm > 0 and '5' in good:
                    for _ in range(12):
                        z_t = K.fk({**axes, **{kk: int(target[kk]) for kk in ('2', '3', '4', '5', '6')}})[2]
                        if z_t >= args.z_min_mm / 1000.0:
                            break
                        target['5'] += 10
                    if _ > 0:
                        print(f'    !! 该目标指尖 z {z_t * 1000:.0f} mm 太低，ID5 抬到 '
                              f'{target["5"]}', flush=True)
                row['source'], row['target'] = 'human', target
                print('    人工目标 ' + ' '.join(f'{k}={target[k]}' for k in manual), flush=True)
                if not args.dry_run:
                    # One publish for every axis the operator touched: chunked move_to sends
                    # 20-pulse rounds, so a big axis keeps stepping after the small ones have
                    # arrived and it looks like the axes run one after another.
                    deltas = {k: target[k] - int(axes[k]) for k in ('2', '3', '4', '5', '6')
                              if abs(target[k] - int(axes[k])) > 2}
                    if deltas:
                        channel.call({'cmd': 'apply', 'deltas': deltas,
                                      'max_step': 300, 'tolerance': 20})
                    if '1' in manual:
                        channel.call({'cmd': 'open', 'to': target['1'], 'tolerance': 16})
                    moves_done += 1
                log.write(json.dumps(row, ensure_ascii=False) + '\n'); log.flush()
                # the manual move owns this iteration: do not judge it with the model's command
                stall, last_cmd = 0, None
                for k in pend:
                    pend[k] = 0.0
                    pend_steps[k] = 0
                continue
            if key in ('c', 'q'):
                if key == 'q':
                    outcome = 'stopped'
                else:
                    outcome = 'close'
                    if not args.dry_run:
                        if args.tip_height_log:
                            tip_h_at_close = tip_height_log(read_axes(channel, quiet=True)[0] or axes,
                                                       obj_top_mm, '（真正闭爪时）')
                        row['close'] = close_and_probe(channel, int(axes['1']), args)
                        close_info = row['close']
                        close_axes = dict(axes)
                        result_id1 = row['close'].get('id1')
                        if dag:
                            cf = run_dir / 'frames' / f'{step:02d}_close.jpg'
                            grab(channel, cf)
                            a_now, _ = read_axes(channel)
                            dag.snap(cf, a_now or axes, 'after_close',
                                     ext_path=grab_ext(run_dir / 'frames' / f'{step:02d}_close_ext.jpg')
                                     if args.save_ext else None)
                        print('    闭爪探测 ' + json.dumps({k: v for k, v in row['close'].items() if k != 'trail'}, ensure_ascii=False), flush=True)
                log.write(json.dumps(row, ensure_ascii=False) + '\n'); break

            target = {}
            for k in AXES:
                if k == '1':
                    continue
                lo, hi = ENVELOPE[k]
                target[k] = int(round(max(lo, min(hi, int(axes[k]) + move[k]))))
            # When the model wants to close, ID1 is not driven to a predicted target:
            # close_and_probe() opens to the current value and steps in until contact.
            want1 = int(axes['1']) if wants_close else int(round(max(ID1_RANGE[0], min(ID1_RANGE[1],
                                                                          int(axes['1']) + move['1']))))
            if not args.dry_run and approach_close and not plan_done:
                target = {k: int(round(max(ENVELOPE[k][0], min(ENVELOPE[k][1],
                                                               int(axes[k]) + move[k]))))
                          for k in AXES if k != '1'}
                target['1'] = int(axes['1'])
                print('    走向闭爪位形 ' + ' '.join(f'ID{k}{move[k]:+.0f}' for k in ('3', '4', '5')),
                      flush=True)
            elif not args.dry_run and not wants_close:
                for k in ('2', '3', '4', '5', '6'):
                    pend[k] += float(move[k])
                ready = {k: int(round(pend[k])) for k in ('2', '3', '4', '5', '6')
                         if abs(pend[k]) >= args.accum_min}
                if ready:
                    for k in ready:
                        pend[k] = 0.0
                    target = {k: int(axes[k]) + ready.get(k, 0) for k in AXES}
                    print('    累积执行 ' + ' '.join(f'ID{k}{v:+d}' for k, v in ready.items()),
                          flush=True)
                else:
                    target = {k: int(axes[k]) for k in AXES}
                    pend_show = {k: round(v) for k, v in pend.items() if abs(v) >= 1}
                    if pend_show:
                        print(f'    （单步都在死区内，累积中 {pend_show}）', flush=True)
            row['target'] = {**target, '1': want1}
            if not args.dry_run:
                row['status'] = move_to(channel, target, chunk=20, sink=None)
                if approach_close:
                    # Only close if the arm actually got to the pose the plan wants to close at:
                    # a dead zone or an envelope clamp can leave 20-70 pulses of gap.
                    now_, _ = read_axes(channel, quiet=True)
                    if now_ is None:
                        wants_close = approach_close = False
                    else:
                        gap = max(abs(float(now_[a]) - close_pose[a]) for a in ('3', '4', '5'))
                        z_now = K.fk({k: float(now_[k]) for k in AXES})[2] * 1000.0
                        print(f'       到位检查：差 {gap:.0f} pulse，指尖 z {z_now:.0f} mm', flush=True)
                        # Always refresh: leaving the pre-move pose here made the diagnostic line
                        # print z 43 mm for a close that actually happened at z 7 mm
                        # (2026-11-19 11:11).
                        axes = {k: int(now_[k]) for k in AXES}
                        # 8-11 mm matters: the tip has to be at the block's height, not above it
                        # (2026-11-21 07:02: reached z 39 mm against a 30 mm block, closed in air
                        # with ID1 619 while the plan asked for z 31 mm).
                        if gap > args.close_gap_max:
                            approach_attempts += 1
                            wants_close = approach_close = False
                            if approach_attempts >= 3:
                                # Do not silently close 10+ pulses away: that is how an 8 mm
                                # height error turned into an empty grasp (2026-11-21 07:02).
                                print(f'    !! 靠近 {approach_attempts} 次仍差 {gap:.0f} pulse'
                                      f'（约 {gap * 0.8:.0f} mm）', flush=True)
                                if args.guards == 'minimal':
                                    wants_close = approach_close = True
                                    plan_done = True
                                elif args.auto_close_pulse > 0 and gap <= args.auto_close_pulse:
                                    # 残差已经很小（默认 ≤15 pulse ≈12 mm），人在这里按 c 也是同样结果
                                    # ——全自动跑的时候不该停在这一步（2026-12-03 用户要求）
                                    print(f'       （差 {gap:.0f} pulse ≤ {args.auto_close_pulse:.0f}，'
                                          f'按当前位形自动闭爪，不再问）', flush=True)
                                    wants_close = approach_close = True
                                    plan_done = True
                                elif ask('       按 c=就按当前位形闭爪 / q=结束这一集 > ') == 'c':
                                    wants_close = approach_close = True
                                    plan_done = True
                                else:
                                    outcome = 'close_not_reached'
                                    break
                # Judge the stall by what the servo actually did: NOT_REACHED alone is not
                # evidence (the 15-pulse deadband leaves residuals every step: 2026-11-10
                # 05:56 the arm moved 594→557→518 and was still called 'table contact').
                moved5 = 0
                if args.depth_stall_abort and target['5'] <= int(axes['5']) - 20:
                    after_axes, _ = read_axes(channel)
                    if after_axes is not None:
                        moved5 = int(after_axes['5']) - int(axes['5'])
                row['id5_moved'] = moved5
                if args.depth_stall_abort and target['5'] <= int(axes['5']) - 20 and moved5 > -8:
                    depth_stalls += 1
                    if depth_stalls >= args.depth_stall_abort:
                        print(f'!! ID5 连续 {depth_stalls} 次命令下降但没动（目标 {target["5"]}，'
                              f'当前 {axes["5"]}）：像是触桌，先抬起 20 mm', flush=True)
                        lift_vertical(channel, axes, 20, 2)
                        depth_stalls = 0
                        if ask('   抬起后：回车=继续这一集 / q=结束 > ') == 'q':
                            outcome = 'depth_blocked'
                            log.write(json.dumps(row, ensure_ascii=False) + '\n')
                            break
                        log.write(json.dumps(row, ensure_ascii=False) + '\n')
                        continue
                else:
                    depth_stalls = 0
                if row['status'] == 'BUS_SILENT':
                    outcome = 'bus_silent'; log.write(json.dumps(row) + '\n'); print('!! 总线静默，中止'); break
                id1_moved = False
                if wants_close and args.close_z_min_mm > 0 and not args.dry_run:
                    # Lift before closing if the tip is below every demonstrated close height.
                    for _ in range(10):
                        z_now = K.fk({k: float(axes[k]) for k in AXES})[2] * 1000.0
                        if z_now >= args.close_z_min_mm:
                            break
                        # ~0.8 mm of tip height per ID5 pulse at these angles
                        lift = min(20, max(2, int(round((args.close_z_min_mm - z_now) * 1.3))))
                        if lift <= 0:
                            break
                        print(f'    !! 闭爪前指尖 z {z_now:.0f} mm 低于 {args.close_z_min_mm:.0f} mm '
                              f'（示范最低 11.6 mm）→ 先抬 ID5 +{lift}', flush=True)
                        move_to(channel, {'5': int(axes['5']) + lift}, chunk=20, sink=None)
                        new_axes, _ = read_axes(channel)
                        if new_axes is None:
                            break
                        axes = new_axes
                if wants_close:
                    if blender is not None:
                        blender.clear()      # never average across a close decision
                    fit_now = (close_fit_pose(float(start_uv[0]), float(start_uv[1]), args.close_id5_offset, args.object)
                               if start_uv[0] is not None else None)
                    if fit_now:
                        # ID3 (wrist pitch) and ID4 (extension) are coupled: pressing the wrist
                        # forward needs a more retracted ID4 for the same tool point. Validation
                        # runs close at ID3 160-280 while the demonstrations sit at ~110, so an
                        # ID4 that looks 15 cm off can still be correct.
                        tp = close_toolpoint(args.object, float(start_uv[0]), float(start_uv[1])) \
                            if start_uv[0] is not None else None
                        if tp:
                            here = K.fk({k: float(axes[k]) for k in AXES})
                            dx_mm = here[0] * 1000 - tp[0]
                            print(f'    示范工具点 x {tp[0]:.0f} z {tp[1]:.0f} mm ｜ 当前 x {here[0] * 1000:.0f} '
                                  f'z {here[2] * 1000:.0f} mm ｜ 差 {dx_mm:+.0f} / '
                                  f'{here[2] * 1000 - tp[1]:+.0f} mm', flush=True)
                            # 2026-12-03: 失败集 dx 中位 -13 mm（成功 -4 mm），
                            # 即模型在离示范还有一段距离时就闭爪 -> 空夹。
                            # 这里只做"退回去再走一次"，目标仍是示范工具点，不发明位置。
                            if (args.forward_fix > 0 and not args.dry_run
                                    and args.forward_fix > abs(dx_mm) > 8.0
                                    and abs(dx_mm) <= args.forward_fix_max):
                                for attempt in range(2):
                                    if abs(dx_mm) <= 8.0:
                                        break
                                    step = forward_step(axes, -dx_mm)
                                    if not step:
                                        break
                                    print(f'    前向误差 {dx_mm:+.0f} mm → 第 {attempt + 1} 次修正 '
                                          f'{step}', flush=True)
                                    move_to(channel, {k: int(axes[k]) + v for k, v in step.items()},
                                            chunk=20, sink=None)
                                    new_axes, _ = read_axes(channel)
                                    if new_axes is None:
                                        break
                                    axes = new_axes
                                    here = K.fk({k: float(axes[k]) for k in AXES})
                                    dx_mm = here[0] * 1000 - tp[0]
                                    print(f'      修正后 差 {dx_mm:+.0f} mm', flush=True)
                    if args.tip_height_log:
                        tip_h_at_close = tip_height_log(read_axes(channel, quiet=True)[0] or axes,
                                                       obj_top_mm, '（真正闭爪时）')
                    row['close'] = close_with_retries(channel, int(axes['1']), args,
                                                      int(axes['5']), row,
                                                      min_id5=(fit_now or {}).get('ID5', 0) - 25
                                                      if fit_now else None, fit=fit_now,
                                                      start_uv=start_uv)
                    close_info = row['close']
                    close_axes = dict(axes)
                    result_id1 = row['close'].get('id1')
                    print('    闭爪探测 ' + json.dumps({k: v for k, v in row['close'].items() if k != 'trail'}, ensure_ascii=False), flush=True)
                    if dag:
                        cf = run_dir / 'frames' / f'{step:02d}_close.jpg'
                        grab(channel, cf)
                        a_now, _ = read_axes(channel)
                        dag.snap(cf, a_now or axes, 'after_close',
                                 ext_path=grab_ext(run_dir / 'frames' / f'{step:02d}_close_ext.jpg')
                                 if args.save_ext else None)
                    outcome = 'close'
                elif abs(want1 - int(axes['1'])) > 5:
                    reply = channel.call({'cmd': 'open', 'to': want1, 'tolerance': 40})
                    got1 = (reply.get('after') or {}).get('1')
                    row['id1_after'] = got1
                    if got1 is not None:
                        id1_moved = abs(got1 - int(axes['1'])) > 5
                        asked = want1 - int(axes['1'])
                        short = want1 > int(axes['1']) and got1 < want1 - 20
                        note = ''
                        if short:
                            note = f'  ← 没走到（请求 {asked:+d} pulse，' + (
                                '小于死区 30，属于正常跳过' if abs(asked) < 30 else '可能是死区或被挡住')
                        print(f'    ID1 {axes["1"]} → {got1}（目标 {want1}）' + note, flush=True)
                    if wants_close:
                        outcome = 'close'
                        result_id1 = got1
                moves_done += 1
                accumulating = any(abs(v) >= 1 for v in pend.values())
                still = (still + 1) if (row['status'] == 'ALREADY_THERE' and not id1_moved
                                        and not accumulating) else 0
                if still >= 2:
                    auto = False
                    print('  !! 连续两步没动：预测量都在死区以下。到位了就按 c，否则 q', flush=True)
                # long accumulation on the same axis means the per-step命令 too small to ever
                # reach the threshold (left-side placements ask ID4 +5/step): flush at 10
                for k in ('2', '3', '4', '5', '6'):
                    if abs(pend[k]) >= 1:
                        pend_steps[k] += 1
                    else:
                        pend_steps[k] = 0
                flush_axes = {k: int(round(pend[k])) for k in ('2', '3', '4', '5', '6')
                              if pend_steps[k] >= 4 and abs(pend[k]) >= 10}
                if flush_axes and not wants_close:
                    for k in flush_axes:
                        pend[k] = 0.0
                        pend_steps[k] = 0
                    print('    攒不起来，直接执行 ' + ' '.join(f'ID{k}{v:+d}' for k, v in flush_axes.items()),
                          flush=True)
                    now2, _ = read_axes(channel, quiet=True)
                    if now2 is not None:
                        move_to(channel, {k: int(now2[k]) + flush_axes.get(k, 0) for k in AXES},
                                chunk=20, sink=None)
            log.write(json.dumps(row, ensure_ascii=False) + '\n'); log.flush()
            if outcome == 'close':
                break

        # Ran out of steps. Do not dump the episode: accept a target (the operator often
        # needs one last nudge, e.g. "3 steps before the close" on 2026-11-14 07:49), apply
        # it, and ask again until the operator closes or ends.
        while outcome == 'max_steps' and not args.dry_run:
            ans = ask(f'跑满 {args.steps} 步。c=闭爪 / 输入目标再走一步（如 3=120 4=600）/ 回车结束 > ')
            if ans == 'c':
                outcome = 'close'
                break
            more = parse_targets(ans) if ans else {}
            if not more:
                break
            cur, _ = read_axes(channel)
            if cur is None:
                break
            tgt = {k2: int(cur[k2]) for k2 in AXES}
            for k2, v2 in more.items():
                lo2, hi2 = ID1_RANGE if k2 == '1' else ENVELOPE[k2]
                if lo2 - 50 <= v2 <= hi2 + 50:
                    tgt[k2] = int(max(lo2, min(hi2, v2)))
            print('   人工目标 ' + ' '.join(f'{k2}={tgt[k2]}' for k2 in more), flush=True)
            if '1' in more:
                channel.call({'cmd': 'open', 'to': tgt['1'], 'tolerance': 16})
            deltas = {k2: tgt[k2] - int(cur[k2]) for k2 in ('2', '3', '4', '5', '6')
                      if abs(tgt[k2] - int(cur[k2])) > 2}
            if deltas:
                channel.call({'cmd': 'apply', 'deltas': deltas, 'max_step': 200, 'tolerance': 20})
            if dag:
                after, _ = read_axes(channel, quiet=True)
                if after is not None:
                    extra = run_dir / 'frames' / f'late{len(dag.files)}.jpg'
                    try:
                        grab(channel, extra)
                        dag.snap(extra, after, 'late',
                                 ext_path=grab_ext(run_dir / 'frames' / f'late{len(dag.files)}_ext.jpg')
                                 if args.save_ext else None)
                    except RuntimeError:
                        pass
            axes, _ = read_axes(channel) or (cur, None)
        result = {'outcome': outcome, 'dry_run': args.dry_run, 'object': args.object,
                  'served_model': getattr(args, 'served_model', ''),
                  'model': str(args.model),
                  'policy': args.policy, 'server': args.server if args.policy == 'remote' else None}
        contact = (close_info or {}).get('contact')
        if outcome == 'close' and not args.dry_run and contact is not True:
            print('!! 闭爪没有确认接触（' + ('夹到上限仍空' if contact is False else '通道异常')
                  + '），不抬升。空夹时把物体挪到夹爪中心，或用 --retry-id5 / --max-id1 调整。')
            result['served_model'] = getattr(args, 'served_model', '')
            result['outcome'] = 'close_empty' if contact is False else 'close_error'
            result['close'] = close_info
            if contact is False:
                # open, lift away from the table, then go home: leaving the arm at ID5 295 made
                # the next run abort with "HOME 没到位 {'5': -70}" twice (2026-11-13 12:52)
                channel.call({'cmd': 'open', 'to': int(ID1_RANGE[0]) + 150, 'tolerance': 16})
                lift_vertical(channel, read_axes(channel)[0] or {}, 60, 3)
                home_fast(channel, tol=20, attempts=2)
        elif outcome == 'close' and not args.dry_run:
            result['id1_after_close'] = result_id1
            print(f'闭爪 → ID1={result_id1}'
                  f'（30 mm 方块 ~500、20 mm 唇膏 ~580、10 mm 笔 / 15 mm 眼霜 ~625、空夹接近 {args.max_id1}）')
            t_lift = time.time()
            axes_after = lift_fast(channel, read_axes(channel)[0] or {}, args.lift_mm)
            print(f'   抬升 {args.lift_mm} mm {time.time() - t_lift:.1f}s', flush=True)
            if axes_after:
                result['id1_after_lift'] = axes_after['1']
                if result_id1 is not None:
                    grew = axes_after['1'] - result_id1
                    result['id1_grew_after_lift'] = grew
                    print(f'抬升后 ID1={axes_after["1"]}（Δ{grew:+d}）'
                          + ('  ← 物体滑了，夹空' if grew > 20 else '  ← 未见滑动'))
            # ID1 near max_id1 means the jaws met each other (empty clamp); a y here is a
            # typo, not a grasp (2026-11-12 13:12 recorded success=True with ID1 623).
            empty = (result_id1 is not None and int(result_id1) >= args.max_id1 - 25
                     and abs(result.get('id1_grew_after_lift') or 0) <= 3)
            answer = args.auto_lift_answer or ask('抬升后木块跟着起来了吗？y/n > ')
            if answer == 'y' and empty:
                print(f'!! 你答了 y，但 ID1={result_id1} 已到空夹阈值（{args.max_id1}），抬升后也没变化 —— '
                      f'这看起来是空夹。按 y 记录还是改成 n？(y=仍记为成功 / 回车=n)', flush=True)
                answer = args.auto_lift_answer or ('y' if ask('> ') == 'y' else 'n')
            result['success'] = answer == 'y'
            # An empty close must NOT be followed by the place-back descent: the jaws are shut
            # and the object is still lying where it was, so lowering them there rams it
            # (2026-11-23 operator: "it closed, lifted, then went straight down onto the
            # object"). Release in the air instead.
            was_empty = (close_info or {}).get('contact') is False or bool(empty)
            if args.place_back and not was_empty:
                result['placed_back'] = place_back_and_home(channel, close_axes, args)
            elif was_empty:
                print('   空夹：不执行放回（夹爪是闭合的，压下去会怼到物体），改为空中张爪', flush=True)
                if args.release_lift_mm > 0:
                    lift_fast(channel, close_axes, args.release_lift_mm)
                channel.call({'cmd': 'open', 'to': int(args.reopen_id1), 'tolerance': 16})
                result['placed_back'] = False
            elif close_axes:
                # release in the air instead of placing: lift 40 mm, open, go HOME
                t_l = time.time()
                if args.release_lift_mm > 0:
                    t_rl = time.time()
                    lift_fast(channel, close_axes, args.release_lift_mm)
                    print(f'   释放前抬升 {args.release_lift_mm} mm {time.time() - t_rl:.1f}s',
                          flush=True)
                channel.call({'cmd': 'open', 'to': int(args.reopen_id1), 'tolerance': 16})
                home_fast(channel, tol=20, attempts=2)
                print(f'   空中释放 + 回 HOME 合计 {time.time() - t_l:.1f}s', flush=True)
                result['released_in_air'] = True
        if servo_info:
            result['servo'] = servo_info
        grab(channel, run_dir / 'final.jpg')
        result['final_axes'] = read_axes(channel)[0]
        if args.tip_height_log:
            result['object_height_mm'] = round(float(obj_h_mm), 1)
            result['object_height_src'] = obj_h_src
            result['tip_height_at_close_mm'] = None if tip_h_at_close is None else round(tip_h_at_close, 1)
            result['object_top_mm'] = None if obj_top_mm is None else round(obj_top_mm, 1)
        if dag:
            record_placement(dag.dir, f)
            aim = result['final_axes']
            dag.snap(run_dir / 'final.jpg', aim, 'final',
                     ext_path=grab_ext(run_dir / 'frames' / 'final_ext.jpg') if args.save_ext else None)
            where = dag.finish(bool(result.get('success')), result.get('id1_after_close'), moves_done)
            result['dagger_dir'] = str(where)
            print(f'DAgger 数据：{where}')
        (run_dir / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=1))
        print(f'结果 {result}\n记录在 {run_dir}')
    log.close()


if __name__ == '__main__':
    main()
