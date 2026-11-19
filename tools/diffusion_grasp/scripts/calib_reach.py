#!/usr/bin/env python3
"""Calibrate the expert's approach pose against where the object sits at HOME.

The probe expert reaches with a constant ID3 = 273, measured on 2026-10-31 with
the block at the usual forward distance (HOME image row v 239-345). Placed
farther (v 142) it closed in front of the block. Same procedure as the lateral law
(pure_vision_grasp data/ground_truth): record the object at HOME, align the arm by
hand to a pose where the open jaws are around it, record that pose, repeat at other
distances, then fit each axis against the HOME pixel (u, v).

Each subcommand opens its own channel and moves nothing, so it never runs at the
same time as the tool you align with (e.g. pure_vision_grasp/scripts/hil_cmd.py).

    python3 scripts/calib_reach.py home      # arm at HOME, object in view
    python3 scripts/calib_reach.py home --wrist   # same, and you will also turn ID2 to the faces
    (align by hand: jaws open around the object, at the height you would close)
    python3 scripts/calib_reach.py aligned   # pairs with the last 'home'
    python3 scripts/calib_reach.py list
    python3 scripts/calib_reach.py fit       # writes data/calib_reach/law.json (grasp point, see cmd_fit)

Object features come from the same OWLv2 detector the expert uses (--detector,
--prompt), so the law is fitted on the numbers the expert will see.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from detect_client import make_detector                 # noqa: E402
from run_recorded_sequence import read_axes             # noqa: E402
from step_client import StepChannel                     # noqa: E402

DIR = ROOT / 'data/calib_reach'
PENDING = DIR / 'pending_home.json'
AXES = ('3', '4', '5', '6')


def snapshot(prompt, kind, out_dir, with_angle=False):
    out_dir.mkdir(parents=True, exist_ok=True)
    with StepChannel() as ch:
        axes, why = read_axes(ch)
        if axes is None:
            sys.exit(f'读不到位形：{why}')
        tips = ch.call({'cmd': 'features'})
        reply = ch.call({'cmd': 'rgb', 'quality': 95})
    if not reply.get('image_b64'):
        sys.exit('取不到图')
    jpeg = base64.b64decode(reply['image_b64'])
    with make_detector(kind) as det:
        img = Image.open(io.BytesIO(jpeg))
        f = det.detect(img, prompt)
        seg = det.segment(img, f['box']) if (with_angle and f.get('box')) else None
    stamp = time.strftime('%Y%m%d_%H%M%S')
    (out_dir / f'{stamp}.jpg').write_bytes(jpeg)
    obj = {k: f.get(k) for k in ('u', 'v', 'w', 'y_top', 'y_bot', 'score', 'box')}
    if seg and seg.get('contour'):
        from expert_any import object_angle_image
        obj['theta_img'], obj['aspect'] = object_angle_image(seg['contour'])
        obj['sam_iou'] = seg.get('iou')
    return {'stamp': stamp, 'axes': axes, 'prompt': prompt, 'object': obj,
            'tips': {k: tips.get(k) for k in ('mu', 'mv', 'tips_ok')}, 'frame': f'{stamp}.jpg'}


def cmd_home(args):
    rec = snapshot(args.prompt, args.detector, DIR / 'frames', with_angle=True)
    rec['id2_aligned'] = bool(args.wrist)
    a, o = rec['axes'], rec['object']
    problem = (f'不在 HOME（ID3={a["3"]}，ID5={a["5"]}），先回 HOME' if int(a['3']) > 130 or int(a['5']) < 560
               else f'HOME 画面里没检测到 {args.prompt!r}' if o['u'] is None else None)
    if problem:
        (DIR / 'frames' / rec['frame']).unlink()
        sys.exit(problem)
    PENDING.write_text(json.dumps(rec, ensure_ascii=False, indent=1))
    print(f'HOME 记好：u={o["u"]} v={o["v"]} w={o["w"]} score={o["score"]}  图像朝向 {o.get("theta_img")}°  位形 {a}')
    print('现在手动对位（爪张开、物体在两指之间、在你会闭爪的高度'
          + ('，并转 ID2 让两指与物体侧面平行' if args.wrist else '') + '），然后跑 calib_reach.py aligned')


def cmd_aligned(args):
    if not PENDING.exists():
        sys.exit('没有待配对的 home 记录，先跑 calib_reach.py home')
    home = json.loads(PENDING.read_text())
    rec = snapshot(home['prompt'], args.detector, DIR / 'frames')
    pair = {'home': home, 'aligned': rec, 'note': args.note or ''}
    (DIR / 'pairs').mkdir(parents=True, exist_ok=True)
    path = DIR / 'pairs' / f'{home["stamp"]}.json'
    path.write_text(json.dumps(pair, ensure_ascii=False, indent=1))
    PENDING.unlink()
    print(f'配对保存 {path.relative_to(ROOT)}')
    print(f'  HOME u={home["object"]["u"]} v={home["object"]["v"]}  →  对位 ' +
          ' '.join(f'{k}={rec["axes"][k]}' for k in ('2',) + AXES) + f'  ID1={rec["axes"]["1"]}')


def load_pairs():
    pairs = [json.loads(p.read_text()) for p in sorted((DIR / 'pairs').glob('*.json'))]
    return [p for p in pairs if p['home']['object']['u'] is not None]


def cmd_list(args):
    pairs = load_pairs()
    for p in pairs:
        h, a = p['home'], p['aligned']['axes']
        print(f'{h["stamp"]}  HOME u={h["object"]["u"]:6.1f} v={h["object"]["v"]:6.1f} w={h["object"]["w"]:4}'
              f'  → ' + ' '.join(f'{k}={a[k]}' for k in AXES) + (f'  # {p["note"]}' if p['note'] else ''))
    print(f'共 {len(pairs)} 对')


def cmd_fit(args):
    """Fit the grasp point, not the servos: ID3/ID4/ID5 are redundant and hand alignments
    pick different mixes for the same point (2026-11-01: ID4 790-899), so a per-servo fit
    had leave-one-out errors of 55-70 pulse on ID3/ID4. Through arm_kinematics.fk each
    aligned pose becomes a grasp point (x, y, z) and a gripper pitch; fitted:
        x, y  = linear in (1, u, v) of the object at HOME
        pitch = linear in the reach sqrt(x^2 + y^2) (how the operator tilts the wrist)
        z     = median alignment height (where the operator would close)"""
    import arm_kinematics as K
    pairs = load_pairs()
    n = len(pairs)
    if n < 4:
        sys.exit(f'只有 {n} 对，至少 4 对')
    u = np.array([p['home']['object']['u'] for p in pairs])
    v = np.array([p['home']['object']['v'] for p in pairs])
    pts = np.array([K.fk(p['aligned']['axes']) for p in pairs])     # x, y, z, reach, pitch
    X = np.column_stack([np.ones(n), u, v])

    def fit(A, y):
        coef, *_ = np.linalg.lstsq(A, y, rcond=None)
        loo = []
        for i in range(n):
            m = np.arange(n) != i
            c, *_ = np.linalg.lstsq(A[m], y[m], rcond=None)
            loo.append(abs(y[i] - A[i] @ c))
        return coef, float(np.max(np.abs(y - A @ coef))), float(np.median(loo)), float(np.max(loo))

    law = {'model': 'cartesian_v1', 'fitted_at': time.strftime('%Y-%m-%d %H:%M:%S'), 'n_pairs': n,
           'tip_m': K.TIP, 'u_range': [float(u.min()), float(u.max())], 'v_range': [float(v.min()), float(v.max())]}
    # quadratic in (u, v): with the range widened to u 106-580, v 74-353 (38 pairs) the linear
    # map missed by up to 26 mm at the edges; quadratic leave-one-out max 13.6 mm
    Q = np.column_stack([np.ones(n), u, v, u * u, u * v, v * v])
    for key, col in (('x', 0), ('y', 1)):
        coef, res, loo_med, loo_max = fit(Q, pts[:, col])
        lin, *_ = np.linalg.lstsq(X, pts[:, col], rcond=None)
        law[key] = {'coef_quad_1_u_v_uu_uv_vv': coef.tolist(), 'coef_1_u_v': lin.tolist(), 'loo_max_m': loo_max}
        print(f'  {key}: 二次公式，留一误差 中位 {loo_med*1000:.1f} 最大 {loo_max*1000:.1f} mm')
    coef, res, loo_med, loo_max = fit(np.column_stack([np.ones(n), pts[:, 3]]), pts[:, 4])
    law['pitch'] = {'coef_1_reach': coef.tolist(), 'loo_max_deg': loo_max}
    print(f'  朝向 = {coef[0]:.1f} {coef[1]/1000:+.4f}*前伸(mm)  度   留一误差 中位 {loo_med:.1f} 最大 {loo_max:.1f}°')
    import cv2
    H, _ = cv2.findHomography(np.column_stack([u, v]).astype(np.float64), pts[:, :2].astype(np.float64), 0)
    law['homography_uv_to_xy_m'] = H.tolist()   # image (u, v) at HOME -> table (x, y); used for object angles
    law['z_align'] = float(np.median(pts[:, 2]))
    print(f'  对位高度 z 中位 {law["z_align"]*1000:.0f} mm（{pts[:, 2].min()*1000:.0f}–{pts[:, 2].max()*1000:.0f}）')
    print(f'  标定覆盖 u {u.min():.0f}–{u.max():.0f}  v {v.min():.0f}–{v.max():.0f}')
    # wrist law from pairs where ID2 was aligned to the object faces: recorded with --wrist,
    # or the first 10 pairs (block square, ID2 500 parallel, confirmed by the operator)
    QUARTER = 375.0      # 90 deg of wrist roll: a square object looks the same, so ID2 and ID2 +- 375 are equivalent
    wp = [p for p in pairs if p['home'].get('id2_aligned') and p['home']['object'].get('theta_img') is not None]
    if len(wp) >= 5:
        A = np.array([[1, p['home']['object']['theta_img'], p['home']['object']['u'], p['home']['object']['v']] for p in wp])
        y0 = np.array([float(p['aligned']['axes']['2']) for p in wp])

        def unwrapped_fit(A, y0):
            y = y0.copy()
            for _ in range(10):
                c, *_ = np.linalg.lstsq(A, y, rcond=None)
                pred = A @ c
                y_new = y0 + QUARTER * np.round((pred - y0) / QUARTER)
                if np.array_equal(y_new, y):
                    break
                y = y_new
            return c, y

        c, y = unwrapped_fit(A, y0)
        loo = []
        for i in range(len(wp)):
            m = np.arange(len(wp)) != i
            ci, _ = unwrapped_fit(A[m], y0[m])
            d = y0[i] - A[i] @ ci
            loo.append(abs(d - QUARTER * round(d / QUARTER)))
        law['id2'] = {'coef_1_theta_u_v': c.tolist(), 'n_pairs': len(wp), 'quarter_pulse': QUARTER,
                      'loo_median_pulse': float(np.median(loo)), 'loo_max_pulse': float(max(loo)),
                      'theta_range': [float(A[:, 1].min()), float(A[:, 1].max())]}
        shifted = int(np.sum(y != y0))
        print(f'  ID2 = {c[0]:.1f} {c[1]:+.2f}*朝向(°) {c[2]:+.3f}*u {c[3]:+.3f}*v   ({len(wp)} 对，{shifted} 对按 ±90° 等价换算)')
        print(f'      留一误差 中位 {np.median(loo):.0f} 最大 {max(loo):.0f} pulse（1° ≈ 4.17 pulse）')
        print(f'      参照：只按物体朝向的旧约定 500 + 4.17*朝向；只补底座转角时 u 的系数约 -0.57')
    else:
        print(f'  ID2：对正过腕的配对只有 {len(wp)} 对，至少 5 对才拟合')
    (DIR / 'law.json').write_text(json.dumps(law, ensure_ascii=False, indent=1))
    print(f'写入 {(DIR / "law.json").relative_to(ROOT)}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('home', 'aligned', 'list', 'fit'))
    ap.add_argument('--prompt', default='a red block')
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--note', help='free text stored with the pair (aligned)')
    ap.add_argument('--wrist', action='store_true',
                    help='home: in this pair you also turn ID2 so the jaws are parallel to the object faces')
    args = ap.parse_args()
    {'home': cmd_home, 'aligned': cmd_aligned, 'list': cmd_list, 'fit': cmd_fit}[args.cmd](args)


if __name__ == '__main__':
    main()
