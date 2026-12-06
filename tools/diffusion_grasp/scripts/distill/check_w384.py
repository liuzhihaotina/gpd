#!/usr/bin/env python3
"""Reference checker for the w384 depth model on the device.

Runs three things on the same 200 rows and prints pulse MAE:
    HEF vs ONNX   (quantisation damage)
    HEF vs teacher
    HEF vs demo

Fill in `run_hef(x15)` with the board-side inference (hailo_platform), and
`run_onnx(x15)` is already implemented with onnxruntime.

    python3 check_w384.py --hef w384.hef --onnx w384.onnx
"""
import argparse
import json

import numpy as np

SH = '/root/autodl-tmp/sla/distill' if False else '.'
ORDER = ['2', '3', '4', '5', '6', '1']


def decode(y_norm, state, ns):
    d_lo = np.array(ns['delta']['min'], np.float32)
    d_hi = np.array(ns['delta']['max'], np.float32)
    g_lo, g_hi = ns['grip']['min'], ns['grip']['max']
    out = np.empty((y_norm.shape[0], y_norm.shape[1], 6), np.float32)
    out[..., :5] = state[:, None, :5] + (y_norm[..., :5] + 1) / 2 * (d_hi - d_lo) + d_lo
    out[..., 5] = (y_norm[..., 5] + 1) / 2 * (g_hi - g_lo) + g_lo
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--val', default='val_depth200.npz')
    ap.add_argument('--norm', default='norm_stats.json')
    ap.add_argument('--onnx', default='w384_depthonly_15ch.onnx')
    ap.add_argument('--hef', default=None, help='填了就跑 HEF 对比')
    args = ap.parse_args()

    z = np.load(args.val, allow_pickle=True)
    x, state = z['x'], z['state']
    ygt, yte = z['y_gt'], z['y_te']
    ns = json.load(open(args.norm))
    print(f'{len(x)} 行，x {x.shape}')

    import onnxruntime as ort
    sess = ort.InferenceSession(args.onnx, providers=['CPUExecutionProvider'])
    iname = sess.get_inputs()[0].name
    p_onnx = np.stack([sess.run(None, {iname: x[i][None]})[0][0] for i in range(len(x))])

    rows = [('ONNX vs demo', p_onnx, ygt), ('ONNX vs teacher', p_onnx, yte)]
    if args.hef:
        p_hef = run_hef(x, args.hef, iname)
        rows += [('HEF vs ONNX', p_hef, p_onnx),
                 ('HEF vs demo', p_hef, ygt),
                 ('HEF vs teacher', p_hef, yte)]

    print(f"\n{'指标':<18}" + ''.join(f'{a:>9s}' for a in ORDER) + f"{'均值':>9s}")
    for name, pa, pb in rows:
        e = np.abs(decode(pa, state, ns) - decode(pb, state, ns)).mean(axis=(0, 1)) * 1000
        print(f'{name:<18}' + ''.join(f'{v:9.1f}' for v in e) + f'{e.mean():9.1f}')
    print('\n参考：w384 fp32 在完整 349 行留出上是 5.2 pulse；w128 是 14.7；teacher 18.0')


def run_hef(x, hef_path, iname):
    """填这里：用 hailo_platform 跑 HEF，返回 (N,10,6) 的**归一化**输出。

    注意 HEF 输出是 uint8（0-255），需要按编译时拟合的 scale/zero-point 还原成
    归一化浮点；如果你们用的是 force_range_out=[-2.5,2.5]，则
        norm = uint8 / 255 * 5.0 - 2.5
    请按实际编译参数改这一行。
    """
    raise NotImplementedError('把板端推理填进 run_hef()')


if __name__ == '__main__':
    main()
