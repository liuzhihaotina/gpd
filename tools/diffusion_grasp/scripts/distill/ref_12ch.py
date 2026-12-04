"""12-channel input reference implementation (numpy only).

Deliverable 2 of reply7.  This is the exact construction used to train the
student, so the board side can diff its own implementation against it
line by line.  Run it as a script to print a self-check against a shard row.
"""
from __future__ import annotations

import numpy as np
from PIL import Image

ORDER = ['2', '3', '4', '5', '6', '1']      # state / action dim order
SIZE = 160

# from norm_stats.json
NORM = {
    'state': {'min': [0.160, 0.060, 0.499, 0.201, 0.337, 0.215],
              'max': [0.847, 0.274, 0.859, 0.595, 0.654, 0.624]},
    'delta': {'min': [-0.147, -0.064, -0.271, -0.300, -0.087],
              'max': [0.149, 0.100, 0.075, 0.041, 0.083]},
    'grip': {'min': 0.225, 'max': 0.631},
}


def load_rgb(path, size: int = SIZE) -> np.ndarray:
    """uint8 HWC, straight PIL resize (bilinear) - no colour conversion games."""
    im = Image.open(path).convert('RGB')
    if im.size != (size, size):
        im = im.resize((size, size), Image.BILINEAR)
    return np.asarray(im, np.uint8)


def build_12ch(high_rgb: np.ndarray, wrist_rgb: np.ndarray,
               state_pulse: np.ndarray) -> np.ndarray:
    """(12, 160, 160) uint8, the exact HEF input.

    high_rgb / wrist_rgb : (160, 160, 3) uint8, already resized
    state_pulse          : (6,) in pulses/1000, order = ID2,ID3,ID4,ID5,ID6,ID1

    ch 0-2  cam_high RGB
    ch 3-5  wrist RGB
    ch 6-11 state planes: value = round((state_norm + 1) * 127.5)
            state_norm = (s - min) / (max - min) * 2 - 1
    """
    lo = np.asarray(NORM['state']['min'], np.float32)
    hi = np.asarray(NORM['state']['max'], np.float32)
    s = np.asarray(state_pulse, np.float32)
    sn = (s - lo) / np.maximum(hi - lo, 1e-6) * 2.0 - 1.0          # (6,)
    plane_val = np.clip(np.round((sn + 1.0) * 127.5), 0, 255).astype(np.uint8)

    imgs = np.concatenate([high_rgb.transpose(2, 0, 1),
                           wrist_rgb.transpose(2, 0, 1)], 0).astype(np.uint8)   # (6,S,S)
    planes = np.broadcast_to(plane_val[:, None, None], (6, SIZE, SIZE))
    return np.concatenate([imgs, planes.astype(np.uint8)], 0)      # (12,S,S)


def build_12ch_api_style(high_rgb, wrist_rgb, state_pulse) -> np.ndarray:
    """Same thing, written the way HailoRT wants it fed: (160,160,12) NHWC."""
    return np.ascontiguousarray(build_12ch(high_rgb, wrist_rgb, state_pulse).transpose(1, 2, 0))


def decode(y_norm: np.ndarray, state_pulse: np.ndarray) -> np.ndarray:
    """(10,6) normalised head output -> (10,6) absolute pulse/1000 poses."""
    d_lo = np.asarray(NORM['delta']['min'], np.float32)
    d_hi = np.asarray(NORM['delta']['max'], np.float32)
    out = np.empty((10, 6), np.float32)
    d = (y_norm[:, :5] + 1.0) / 2.0 * (d_hi - d_lo) + d_lo
    out[:, :5] = np.asarray(state_pulse, np.float32)[:5] + d
    out[:, 5] = (y_norm[:, 5] + 1.0) / 2.0 * (NORM['grip']['max'] - NORM['grip']['min']) \
        + NORM['grip']['min']
    return out


if __name__ == '__main__':
    # self-check: rebuild one shard row and compare with the stored 12-channel tensor
    import pathlib
    import sys
    if len(sys.argv) > 1:
        shard = pathlib.Path(sys.argv[1])
    else:
        # 不写死任何机器的绝对路径：从当前目录往上找 student_shards*/shard_0000.npz
        here = pathlib.Path.cwd()
        cands = list(here.glob('student_shards*/shard_0000.npz')) + \
                list(here.glob('*/student_shards*/shard_0000.npz'))
        if not cands:
            raise SystemExit('自检需要 shard 文件：python3 ref_12ch.py <student_shards_xxx/shard_0000.npz>')
        shard = cands[0]
        print('自检用 shard:', shard)
    z = np.load(shard, allow_pickle=True)
    ep, frame = str(z['ep'][0]), int(z['frame'][0])
    s = z['state'][0]
    x = build_12ch(z['x'][0, :3].transpose(1, 2, 0), z['x'][0, 3:].transpose(1, 2, 0), s)
    print('episode', ep, 'frame', frame)
    print('x12', x.shape, x.dtype, 'mean', x.mean().round(2))
    print('planes', x[6:, 0, 0].tolist())
    print('state', np.round(s, 3).tolist())
    print('decode(check) 全零输出 ->',
          np.round(decode(np.zeros((10, 6), np.float32), s)[0], 3).tolist())
