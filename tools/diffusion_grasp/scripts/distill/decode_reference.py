#!/usr/bin/env python3
"""Bit-exact reference for the 15ch depth model: ONNX output -> pulses.

Writes a small text report that both sides can diff line by line:
    row index, state, y_gt (normalised), ONNX raw output, decoded absolute actions,
    and the per-dim absolute error in pulses.
"""
import json
import pathlib
import sys

import numpy as np
import onnxruntime as ort

SH = pathlib.Path('/root/autodl-tmp/sla/distill')
ONNX = SH / 'ckpt15d/student_safe_15ch_160_w128_innorm.onnx'
NS = json.loads((SH / 'student_shards15d/norm_stats.json').read_text())
ORDER = ['2', '3', '4', '5', '6', '1']

d_lo = np.array(NS['delta']['min'], np.float32)
d_hi = np.array(NS['delta']['max'], np.float32)
g_lo, g_hi = NS['grip']['min'], NS['grip']['max']


def decode(y_norm, state):
    out = np.empty((y_norm.shape[0], 6), np.float32)
    d = (y_norm[:, :5] + 1) / 2 * (d_hi - d_lo) + d_lo
    out[:, :5] = state[:5] + d
    out[:, 5] = (y_norm[:, 5] + 1) / 2 * (g_hi - g_lo) + g_lo
    return out


sess = ort.InferenceSession(str(ONNX), providers=['CPUExecutionProvider'])
iname = sess.get_inputs()[0].name

# 取留出集里的深度行：与 eval_distill --holdout-episodes 60 同一批
eps = sorted({str(e) for f in sorted((SH / 'student_shards15d').glob('shard_*.npz'))
              for e in np.load(f, allow_pickle=True)['ep']})
rng = np.random.default_rng(0)
hold = set(rng.choice(eps, size=min(60, len(eps)), replace=False).tolist())

rows = []
for f in sorted((SH / 'student_shards15d').glob('shard_*.npz')):
    z = np.load(f, allow_pickle=True)
    for i, e in enumerate(z['ep']):
        if str(e) in hold:
            rows.append((z['x'][i], z['state'][i], z['y_gt'][i], str(e), int(z['frame'][i])))
print(f'留出深度行 {len(rows)}')

errs = []
for k in (0, 1, 2):
    x, state, ygt, eid, fr = rows[k]
    raw = sess.run(None, {iname: x[None]})[0][0]           # (10,6) normalised
    pred = decode(raw, state)
    gt = decode(ygt, state)
    e = np.abs(pred - gt).mean(0) * 1000
    errs.append(e)
    print(f'\n--- row {k}  {eid} frame {fr}')
    print('  state   ', np.round(state, 3).tolist())
    print('  y_gt[0] ', np.round(ygt[0], 3).tolist())
    print('  raw[0]  ', np.round(raw[0], 3).tolist())
    print('  pred[0] ', np.round(pred[0], 3).tolist())
    print('  gt[0]   ', np.round(gt[0], 3).tolist())
    print('  |err| 逐维(pulse) ', np.round(e, 1).tolist(), ' 均值', round(float(e.mean()), 2))

e = np.mean(errs, 0)
print('\n三行平均 逐维', dict(zip(ORDER, np.round(e, 1).tolist())), '均值', round(float(e.mean()), 2))

# 全留出集（快）为了给出与 eval_distill 可比的数字
allerr = []
for k in range(len(rows)):
    x, state, ygt, eid, fr = rows[k]
    raw = sess.run(None, {iname: x[None]})[0][0]
    allerr.append(np.abs(decode(raw, state) - decode(ygt, state)).mean(0) * 1000)
A = np.array(allerr)
print(f'\n全部 {len(A)} 行：{dict(zip(ORDER, np.round(A.mean(0), 1).tolist()))} 均值 {A.mean():.2f}')
print('norm_stats 路径', SH / 'student_shards15d/norm_stats.json')
print('delta', np.round(d_lo, 3).tolist(), '->', np.round(d_hi, 3).tolist())
print('grip', g_lo, '->', g_hi)
