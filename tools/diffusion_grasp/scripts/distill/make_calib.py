#!/usr/bin/env python3
"""Pick a calibration set for the Hailo quantiser (Q10).

Output calib_512.npz:
    x          uint8   (512, 12, 160, 160)   exactly what the HEF input is
    state_norm float32 (512, 6)
    ep         object  (512,)                episode id (traceability)

Frames are spread evenly over the shards so the range covers all 857 episodes
rather than a few scenes at the front.  The 6 state planes are filled with
round((norm + 1) * 127.5), the same encoding the training script uses.
"""
from __future__ import annotations
import argparse, pathlib
import numpy as np

N = 512
S = 160


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--shards', default='/root/autodl-tmp/sla/distill/student_shards')
    ap.add_argument('--out', default='/root/autodl-tmp/sla/distill/calib_512.npz')
    args = ap.parse_args()

    files = sorted(pathlib.Path(args.shards).glob('shard_*.npz'))
    per = max(1, N // len(files))
    xs, sn, ep = [], [], []
    for f in files:
        z = np.load(f, allow_pickle=True)
        x6 = z['x']
        take = np.linspace(0, len(x6) - 1, min(per, len(x6))).astype(int)
        xs.append(x6[take])
        sn.append(z['state_norm'][take])
        ep.extend(np.asarray(z['ep'], dtype=object)[take].tolist())
    x6 = np.concatenate(xs)[:N]
    sn = np.concatenate(sn)[:N].astype(np.float32)
    planes = np.round((sn + 1.0) * 127.5).clip(0, 255).astype(np.uint8)
    x = np.concatenate([x6[:len(sn)],
                        planes[:, :, None, None].repeat(S, 2).repeat(S, 3)], 1)
    np.savez_compressed(args.out, x=x, state_norm=sn, ep=np.array(ep[:len(x)], dtype=object))
    p = pathlib.Path(args.out)
    print(f'{p}  {len(x)} 行  {p.stat().st_size/1e6:.0f} MB  x{tuple(x.shape)}')


if __name__ == '__main__':
    main()
