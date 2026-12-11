"""Three-way comparison on the same held-out frames: local teacher / remote teacher / student.

  local  = ours20a running in-process on the 5070 Ti (JAX)
  remote = the stored teacher labels produced by the cloud serve (labels_holdout60)
  student= w384 depth ONNX

Reference is the recorded demonstration: the pose one control step after the frame
(chunk[0] is "the next target", so chunk[k] aligns with pose[t+k+1]).

    XLA_PYTHON_CLIENT_MEM_FRACTION=0.8 PYTHONPATH=third_party/SLA/src \
      python3 scripts/eval_three_way.py
"""
from __future__ import annotations

import json
import pathlib

import numpy as np
import onnxruntime as ort
from PIL import Image

ORDER = ('2', '3', '4', '5', '6', '1')
SIZE = 160
LABELS = pathlib.Path('/home/dir/ws/backup/sla_distill/labels_holdout60')
EPI = pathlib.Path('data/episodes')
ONNX = '/home/dir/ws/docs/加速板/distill/onnx_v6/w384_depthonly_15ch.onnx'
NORM = '/home/dir/ws/docs/加速板/distill/onnx_v6/norm_stats.json'


def resize(im):
    if im.size != (SIZE, SIZE):
        im = im.resize((SIZE, SIZE), Image.BILINEAR)
    return np.asarray(im.convert('RGB'), np.uint8)


def main() -> None:
    from openpi.training import config as _config
    from openpi.policies import policy_config
    cfg = _config.get_config('train_ours')
    policy = policy_config.create_trained_policy(cfg, 'models/ours20a_29999',
                                                 repack_transforms=cfg.data.repack_transforms)

    ns = json.load(open(NORM))
    dlo = np.array(ns['delta']['min'], np.float32)
    dhi = np.array(ns['delta']['max'], np.float32)
    glo, ghi = ns['grip']['min'], ns['grip']['max']
    sess = ort.InferenceSession(ONNX, providers=['CPUExecutionProvider'])
    iname = sess.get_inputs()[0].name

    rows = []
    for npz in sorted(LABELS.glob('*.npz')):
        eid = npz.stem
        ep = EPI / eid
        if not (ep / 'steps.jsonl').exists():
            continue
        z = np.load(npz)
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        T = min(len(steps), len(z['state']))
        for j in range(T):
            s = steps[j]
            fr = ep / 'frames'
            wpath = fr / s['frame']
            epath = fr / (s.get('frame_ext') or s['frame'])
            if not wpath.exists():
                continue
            wrist = np.asarray(Image.open(wpath).convert('RGB'))
            high = (np.asarray(Image.open(epath).convert('RGB'))
                    if epath.exists() else np.zeros((480, 848, 3), np.uint8))
            stem = pathlib.Path(s['frame']).stem
            slot = wrist
            for suf in ('_depth_rgb.png', '_depth_rgb.jpg', '_depth_rgb.jpeg'):
                p = fr / f'{stem}{suf}'
                if p.exists():
                    slot = np.asarray(Image.open(p).convert('RGB'))
                    break
            state = np.array([float(s['axes'][k]) / 1000.0 for k in ORDER], np.float32)
            nxt = steps[min(j + 1, T - 1)]
            demo = np.array([float(nxt['axes'][k]) for k in ORDER], np.float32)

            obs = {
                'observation.images.cam_high': high,
                'observation.images.cam_left_wrist': wrist,
                'observation.images.cam_right_wrist': slot,
                'observation.state': state,
                'action': np.zeros((50, 6), np.float32),
                'prompt': 'grasp the object on the table',
            }
            pl = np.asarray(policy.infer(obs)['actions'][0])[:6] * 1000.0

            sn = np.clip((state - np.array(ns['state']['min'])) /
                         (np.array(ns['state']['max']) - np.array(ns['state']['min'])) * 2 - 1, -1, 1)
            planes = np.broadcast_to(np.round((sn + 1) * 127.5).clip(0, 255).astype(np.uint8)[:, None, None],
                                     (6, SIZE, SIZE))
            x = np.concatenate([resize(Image.fromarray(high)).transpose(2, 0, 1),
                                resize(Image.fromarray(wrist)).transpose(2, 0, 1),
                                resize(Image.fromarray(slot)).transpose(2, 0, 1), planes], 0)[None]
            y = sess.run(None, {iname: x})[0][0]
            ps = np.empty(6, np.float32)
            ps[:5] = state[:5] + (y[0, :5] + 1) / 2 * (dhi - dlo) + dlo
            ps[5] = (y[0, 5] + 1) / 2 * (ghi - glo) + glo
            ps *= 1000.0

            pr = z['action'][j, 0].astype(np.float32) * 1000.0
            rows.append((demo, pl, pr, ps))
        if len(rows) >= 1200:
            break

    G = np.stack([r[0] for r in rows])
    L = np.stack([r[1] for r in rows])
    R = np.stack([r[2] for r in rows])
    S = np.stack([r[3] for r in rows])
    print(f'{len(G)} 帧（60 集留出，未参与训练）\n')
    print(f"{'指标':<20}" + ''.join(f'{a:>8s}' for a in ORDER) + f"{'均值':>9s}")
    for name, A in (('本地教师 vs 示范', L), ('远程教师 vs 示范', R), ('学生 vs 示范', S)):
        d = np.abs(A - G).mean(0)
        print(f'{name:<20}' + ''.join(f'{v:8.1f}' for v in np.append(d, d.mean())))
    print(f"\n本地 vs 远程教师（同帧同权重、不同进程）: 均值 {np.abs(L - R).mean():.1f} pulse")
    print(f"夹爪方向一致: 本地 {np.mean(np.sign(L[:,5]-G[:,5])==np.sign(S[:,5]-G[:,5])):.0%} / "
          f"远程 {np.mean(np.sign(R[:,5]-G[:,5])==np.sign(S[:,5]-G[:,5])):.0%}（vs 学生）")
    print(f"ID4 方向一致: 本地 {np.mean(np.sign(L[:,2]-G[:,2])==np.sign(S[:,2]-G[:,2])):.0%} / "
          f"远程 {np.mean(np.sign(R[:,2]-G[:,2])==np.sign(S[:,2]-G[:,2])):.0%}")


if __name__ == '__main__':
    main()
