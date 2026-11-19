#!/usr/bin/env python3
"""Dry-run probe of the 9 placement cells: does the policy want to pitch the wrist first?

No motion at all: one frame from the wrist camera, one remote inference, print what the
policy would do over the next few steps. Use it to decide where to collect corrections,
and re-run it after retraining to see whether the "pitch first" cells disappeared.

    python3 scripts/probe_cells.py --server 127.0.0.1:18000
    python3 scripts/probe_cells.py --compare data/probe_cells_20261110_140000.json

Cells are visited in a fixed order (left to right, top to bottom):
    1 左上   2 中上   3 右上       (v small = far)
    4 左中   5 中中   6 右中
    7 左下   8 中下   9 右下       (v large = near)

Verdict: "先压腕" when the first 3 predicted steps raise ID3 by >40 pulse while ID4
retracts less than 30 (wrist down, arm not extending) — the combination that is absent
from the demonstrations and drives the jaws into the table.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
sys.path.insert(0, str(ROOT / '.pydeps'))
sys.path.insert(0, str(ROOT / 'sla_integration'))

from policy_v2 import AXES                                   # noqa: E402
from run_recorded_sequence import read_axes                  # noqa: E402
from step_client import StepChannel                          # noqa: E402
from openpi_client.websocket_client_policy import WebsocketClientPolicy  # noqa: E402

REMOTE_ORDER = ('2', '3', '4', '5', '6', '1')
CELLS = [('1 左上', 0, 0), ('2 中上', 1, 0), ('3 右上', 2, 0),
         ('4 左中', 0, 1), ('5 中中', 1, 1), ('6 右中', 2, 1),
         ('7 左下', 0, 2), ('8 中下', 1, 2), ('9 右下', 2, 2)]


BANDS = ((380, 430), (430, 470), (470, 520), (520, 600))


def band_of(id6: float):
    for lo, hi in BANDS:
        if lo <= id6 < hi:
            return (lo, hi)
    return None


def reference_poses(object_name: str):
    """Median demonstrated pose (ID3, ID4, ID5) at the closing step, per ID6 band."""
    import csv
    data = ROOT / 'data/episodes'
    out = {}
    for r in csv.DictReader(open(data / 'index.csv')):
        if object_name and r['object'] != object_name:
            continue
        steps = [json.loads(l) for l in open(data / r['id'] / 'steps.jsonl') if l.strip()]
        cum, onset = 0.0, None
        for i, st in enumerate(steps):
            cum += st['delta']['1']
            if onset is None and cum > 50:
                onset = i
        i = onset if onset is not None else len(steps) - 1
        pose = {k: steps[i]['axes'][k] + steps[i]['delta'][k] for k in ('3', '4', '5', '6')}
        b = band_of(pose['6'])
        if b:
            out.setdefault(b, []).append((pose['3'], pose['4'], pose['5']))
    return {b: tuple(np.median(np.array(v), axis=0)) for b, v in out.items()}


def frame_from(channel) -> np.ndarray:
    import base64
    import io
    from PIL import Image
    for _ in range(3):
        reply = channel.call({'cmd': 'rgb', 'quality': 95})
        if reply.get('image_b64'):
            img = Image.open(io.BytesIO(base64.b64decode(reply['image_b64']))).convert('RGB')
            return np.asarray(img.resize((224, 224)))
        time.sleep(0.3)
    raise SystemExit(f'取不到画面：{reply.get("status")} {reply.get("reason")}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--server', default='127.0.0.1:18000')
    ap.add_argument('--prompt', default='grasp the object on the table')
    ap.add_argument('--object', default='unknown_object')
    ap.add_argument('--horizon', type=int, default=12, help='how many predicted steps to inspect')
    ap.add_argument('--samples', type=int, default=3, help='median over N inferences (sampling is noisy)')
    ap.add_argument('--open-id1', type=int, default=313,
                    help='jaw value considered "open" (HOME); closing is detected above it')
    ap.add_argument('--compare', type=Path, help='previous probe json to diff against')
    ap.add_argument('--ref-object', default='little_orange_45mm',
                    help='use this object\'s demonstrated close poses as the reference (empty = all)')
    args = ap.parse_args()

    host, _, port = args.server.partition(':')
    policy = WebsocketClientPolicy(host, int(port))
    refs = reference_poses(args.ref_object) if args.ref_object is not None else {}
    if refs:
        print('参考位形（该物体闭爪中位）：' + '  '.join(
            f'ID6 {lo}-{hi}: ID3 {v[0]:.0f} ID4 {v[1]:.0f} ID5 {v[2]:.0f}' for (lo, hi), v in sorted(refs.items())))
    rows, t0 = [], time.time()

    with StepChannel() as channel:
        axes, why = read_axes(channel)
        if axes is None:
            raise SystemExit(f'读不到位形：{why}')
        print(f'起点位形 ' + ' '.join(f'{k}={axes[k]}' for k in ('2', '3', '4', '5', '6', '1')))
        for label, ci, cj in CELLS:
            key = input(f'\n把物体摆到【{label}】，机械臂在 HOME，回车=测量（q=结束）> ').strip().lower()
            if key == 'q':
                break
            axes, why = read_axes(channel)
            if axes is None:
                print(f'  读不到位形：{why}')
                continue
            img = frame_from(channel)
            obs = {'images': {k: img for k in ('cam_high', 'cam_left_wrist', 'cam_right_wrist')},
                   'joint_state': np.array([float(axes[k]) / 1000.0 for k in REMOTE_ORDER], np.float32),
                   'prompt': args.prompt}
            t = time.time()
            draws = [np.asarray(policy.infer(obs)['actions'], dtype=np.float64) * 1000.0
                     for _ in range(max(1, args.samples))]
            act = np.median(np.stack(draws), axis=0) if len(draws) > 1 else draws[0]
            h = max(1, args.horizon)
            idx = {k: REMOTE_ORDER.index(k) for k in AXES}
            # The bad posture shows up mid-plan, not in the first step: the model descends,
            # then pitches the wrist (ID3 up) while the arm stays retracted (ID4 high).
            # In the demonstrations ID3 > 150 only appears together with ID4 540-586.
            # Data: ID3 150-180 pairs with ID4 up to 798, so that overlap is still normal.
            # The clearly unseen combination is ID3 >= 200 together with ID4 >= 650
            # (ID3 180-220 only ever appears with ID4 <= 586).
            press_at = next((i for i in range(min(h, len(act)))
                             if act[i][idx['3']] >= 200 and act[i][idx['4']] >= 650), None)
            press = press_at is not None
            d3 = act[:h, idx['3']] - float(axes['3'])
            d5 = act[h - 1, idx['5']] - float(axes['5'])
            # Compare the pose at the model's OWN closing moment (first step where it opens
            # the jaws) with the demonstrated close pose in the same ID6 band. Comparing the
            # end of the 50-step plan was wrong: the plan ends at a hover pose.
            # "closing" = the jaw target passes the calibrated open value (313 in HOME).
            # Comparing against the live ID1 broke when the arm sat at ID1=225: every plan
            # looked like it closed at step 0 (2026-11-12 04:31).
            open_id1 = float(args.open_id1)
            close_step = next((i for i in range(len(act)) if act[i][idx['1']] > open_id1 + 30), None)
            pick = close_step if close_step is not None else len(act) - 1
            end = {k: float(act[pick][idx[k]]) for k in ('3', '4', '5', '6')}
            band = band_of(end['6'])
            dev = None
            if band and band in refs:
                ref = refs[band]
                dev = (end['3'] - ref[0], end['4'] - ref[1], end['5'] - ref[2])
            wrong = dev is not None and (abs(dev[1]) > 40 or abs(dev[2]) > 50)
            if wrong:
                verdict = (f'终点偏离示范 ΔID3 {dev[0]:+.0f} ΔID4 {dev[1]:+.0f} ΔID5 {dev[2]:+.0f}'
                           f'  ← 需纠错')
            elif press:
                verdict = f'压腕不伸臂 @第{press_at}步 ← 需纠错'
            else:
                verdict = '正常'
            rows.append({'cell': label, 'i': ci, 'j': cj, 'axes': {k: int(axes[k]) for k in AXES},
                         'end': {k: round(v, 1) for k, v in end.items()},
                         'dev': None if dev is None else [round(x, 1) for x in dev],
                         'need_correction': bool(wrong or press),
                         'press_wrist': press, 'press_at': press_at})
            when = f'闭爪@{close_step}' if close_step is not None else '计划内不闭爪'
            print(f"  {when:>10s}  ID3 {end['3']:4.0f} ID4 {end['4']:4.0f} ID5 {end['5']:4.0f} ID6 {end['6']:4.0f}"
                  + (f"  Δ({dev[0]:+.0f},{dev[1]:+.0f},{dev[2]:+.0f})" if dev else '')
                  + f"   {verdict}   ({time.time() - t:.1f}s)")

    out = ROOT / 'data' / f'probe_cells_{time.strftime("%Y%m%d_%H%M%S")}.json'
    out.write_text(json.dumps({'object': args.object, 'horizon': args.horizon, 'rows': rows},
                              ensure_ascii=False, indent=1))
    bad = [r['cell'] for r in rows if r['need_correction']]
    print(f'\n{len(rows)} 格完成，需要纠错 {len(bad)} 格：{", ".join(bad) or "无"}')
    print(f'记录 {out}')

    if args.compare and args.compare.exists():
        old = json.loads(args.compare.read_text())
        old_bad = {r['cell'] for r in old['rows'] if r['press_wrist']}
        print(f'\n对比 {args.compare.name}：当时先压腕 {len(old_bad)} 格')
        for r in rows:
            was = r['cell'] in old_bad
            if was != r['press_wrist']:
                print(f"  {r['cell']}: {'先压腕 → 正常' if was else '正常 → 先压腕'}")
        if old_bad == set(bad):
            print('  没有变化')


if __name__ == '__main__':
    main()
