"""Build val_depth200.npz — 200 held-out depth rows in the exact 15-channel form.

Output fields
  x        uint8   (200,15,160,160)
  state    float32 (200,6)   raw pulse/1000, order 2,3,4,5,6,1
  y_gt     float32 (200,10,6) normalized demo target
  y_te     float32 (200,10,6) normalized teacher target (ours20a/29999)
  ep       object  (200,)
  frame    int32   (200,)
"""
import json
import pathlib

import numpy as np

SH = pathlib.Path('/root/autodl-tmp/sla/distill')
S = 160
N = 200

files = sorted((SH / 'student_shards15').glob('shard_*.npz'))
eps = sorted({str(e) for f in files for e in np.load(f, allow_pickle=True)['ep']})
rng = np.random.default_rng(0)
hold = set(rng.choice(eps, size=60, replace=False).tolist())

xs, gts, tes, sts, sns, eps_o, frs = [], [], [], [], [], [], []
for f in files:
    z = np.load(f, allow_pickle=True)
    m = np.array([str(e) in hold for e in z['ep']]) & z['has_depth'].astype(bool)
    idx = np.nonzero(m)[0]
    if len(idx) == 0:
        continue
    xs.append(z['x'][idx])
    gts.append(z['y_gt'][idx])
    tes.append(z['y_te'][idx])
    sts.append(z['state'][idx])
    sns.append(z['state_norm'][idx])
    eps_o.extend([str(e) for e in z['ep'][idx]])
    frs.extend([int(x) for x in z['frame'][idx]])

x9 = np.concatenate(xs)
ygt = np.concatenate(gts)
yte = np.concatenate(tes)
state = np.concatenate(sts)
sn = np.concatenate(sns)
print('holdout depth rows', len(x9))

take = np.linspace(0, len(x9) - 1, N).astype(int)
x9, ygt, yte, state, sn = x9[take], ygt[take], yte[take], state[take], sn[take]
planes = np.round((sn + 1.0) * 127.5).clip(0, 255).astype(np.uint8)
x15 = np.concatenate([x9, planes[:, :, None, None].repeat(S, 2).repeat(S, 3)], 1).astype(np.uint8)

out = SH / 'onnx_v6/val_depth200.npz'
out.parent.mkdir(exist_ok=True)
np.savez_compressed(out, x=x15, state=state.astype(np.float32), y_gt=ygt.astype(np.float32),
                    y_te=yte.astype(np.float32),
                    ep=np.array([eps_o[i] for i in take], dtype=object),
                    frame=np.array([frs[i] for i in take], np.int32))
print(out, x15.shape, 'MB', round(out.stat().st_size / 1e6, 1))
