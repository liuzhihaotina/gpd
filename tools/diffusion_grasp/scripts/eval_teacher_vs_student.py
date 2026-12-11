"""Teacher (local 5070 Ti) vs student (ONNX) on the same held-out episodes.

Both see the same three images and the same state; the reference is the recorded
human demonstration.  Reports per-dimension MAE in pulses at k=1..5 and the
gripper open/close agreement.

    XLA_PYTHON_CLIENT_MEM_FRACTION=0.8 PYTHONPATH=third_party/SLA/src \
      python3 scripts/eval_teacher_vs_student.py --episodes 12
"""
from __future__ import annotations

import argparse
import json
import pathlib

import numpy as np
import onnxruntime as ort
from PIL import Image

ORDER = ('2', '3', '4', '5', '6', '1')
SIZE = 160


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', default='models/ours20a_29999')
    ap.add_argument('--onnx', default='/home/dir/ws/docs/加速板/distill/onnx_v6/w384_depthonly_15ch.onnx')
    ap.add_argument('--norm', default='/home/dir/ws/docs/加速板/distill/onnx_v6/norm_stats.json')
    ap.add_argument('--data', default='data/episodes')
    ap.add_argument('--episodes', type=int, default=12)
    ap.add_argument('--holdout', type=int, default=60)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()

    # 与训练一致：60 集留出
    eps_all = sorted(p.name for p in pathlib.Path(args.data).iterdir() if p.is_dir())
    rng = np.random.default_rng(args.seed)
    hold = set(rng.choice(eps_all, size=min(args.holdout, len(eps_all)), replace=False).tolist())
    eps = [e for e in sorted(hold) if (pathlib.Path(args.data) / e / 'frames').exists()][: args.episodes]
    print(f'评估 {len(eps)} 集（留出集里带帧的）', flush=True)

    from openpi.training import config as _config
    from openpi.policies import policy_config
    cfg = _config.get_config('train_ours')
    policy = policy_config.create_trained_policy(cfg, args.ckpt,
                                                 repack_transforms=cfg.data.repack_transforms)

    ns = json.load(open(args.norm))
    dlo = np.array(ns['delta']['min'], np.float32)
    dhi = np.array(ns['delta']['max'], np.float32)
    glo, ghi = ns['grip']['min'], ns['grip']['max']
    sess = ort.InferenceSession(args.onnx, providers=['CPUExecutionProvider'])
    iname = sess.get_inputs()[0].name

    def resize(im):
        if im.size != (SIZE, SIZE):
            im = im.resize((SIZE, SIZE), Image.BILINEAR)
        return np.asarray(im.convert('RGB'), np.uint8)

    def student_obs(high, wrist, slot3, state):
        sn = np.clip((state - np.array(ns['state']['min'])) /
                     (np.array(ns['state']['max']) - np.array(ns['state']['min'])) * 2 - 1, -1, 1)
        planes = np.round((sn + 1) * 127.5).clip(0, 255).astype(np.uint8)[:, None, None]
        planes = np.broadcast_to(planes, (6, SIZE, SIZE))
        x = np.concatenate([high.transpose(2, 0, 1), wrist.transpose(2, 0, 1),
                            slot3.transpose(2, 0, 1), planes], 0)[None]
        return x

    e_t, e_s, gt_all, ps_all, pt_all = [], [], [], [], []
    for e in eps:
        ep = pathlib.Path(args.data) / e
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        for s in steps:
            fr = ep / 'frames'
            wpath = fr / s['frame']
            epath = fr / (s.get('frame_ext') or s['frame'])
            if not wpath.exists():
                continue
            wrist = np.asarray(Image.open(wpath).convert('RGB'))
            high = np.asarray(Image.open(epath).convert('RGB')) if epath.exists() else np.zeros((480, 848, 3), np.uint8)
            stem = pathlib.Path(s['frame']).stem
            slot = wrist
            for suf in ('_depth_rgb.png', '_depth_rgb.jpg'):
                p = fr / f'{stem}{suf}'
                if p.exists():
                    slot = np.asarray(Image.open(p).convert('RGB'))
                    break
            state = np.array([float(s['axes'][k]) / 1000.0 for k in ORDER], np.float32)
            gt = np.array([float(s['axes'][k]) + float(s['delta'][k]) for k in ORDER], np.float32) / 1000.0

            obs = {
                'observation.images.cam_high': high,
                'observation.images.cam_left_wrist': wrist,
                'observation.images.cam_right_wrist': slot,
                'observation.state': state,
                'action': np.zeros((50, 6), np.float32),
                'prompt': 'grasp the object on the table',
            }
            pt = np.asarray(policy.infer(obs)['actions'][0])[:6] * 1000.0
            x = student_obs(resize(Image.fromarray(high)), resize(Image.fromarray(wrist)),
                            resize(Image.fromarray(slot)), state)
            y = sess.run(None, {iname: x})[0][0]
            ps = np.empty(6, np.float32)
            ps[:5] = state[:5] + (y[0, :5] + 1) / 2 * (dhi - dlo) + dlo
            ps[5] = (y[0, 5] + 1) / 2 * (ghi - glo) + glo
            ps *= 1000.0
            gt_all.append(gt * 1000.0)
            pt_all.append(pt)
            ps_all.append(ps)

    G = np.array(gt_all); T = np.array(pt_all); S = np.array(ps_all)
    print(f'\n{len(G)} 帧（留出集，未参与训练）')
    print(f"{'指标':<18}" + ''.join(f'{a:>8s}' for a in ORDER) + f"{'均值':>9s}")
    for name, A in (('教师 vs 示范', T), ('学生 vs 示范', S)):
        d = np.abs(A[:, :5] - G[:, :5]).mean(0)
        print(f'{name:<18}' + ''.join(f'{v:8.1f}' for v in np.append(d, d.mean())))
    gdir_t = np.sign(T[:, 5] - G[:, 5])
    gdir_s = np.sign(S[:, 5] - G[:, 5])
    print(f"\n夹爪方向一致（教师/学生 vs 示范）: {np.mean(gdir_t == gdir_s):.0%}")
    print(f"ID4 方向一致: {np.mean(np.sign(T[:,2]-G[:,2]) == np.sign(S[:,2]-G[:,2])):.0%}")


if __name__ == '__main__':
    main()
