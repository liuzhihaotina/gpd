import json
import numpy as np
import onnxruntime as ort

SH = '/root/autodl-tmp/sla/distill'
ns = json.load(open(f'{SH}/onnx_v6/norm_stats.json'))
z = np.load(f'{SH}/onnx_v6/val_depth200.npz', allow_pickle=True)
x, state = z['x'], z['state']
sess = ort.InferenceSession(f'{SH}/ck_final_w384/student_safe_15ch_160_w384_innorm.onnx',
                            providers=['CPUExecutionProvider'])
iname = sess.get_inputs()[0].name
out = np.stack([sess.run(None, {iname: x[i][None]})[0][0] for i in range(len(x))])
print('=== 1. ONNX 输出范围（决定 force_range_out）')
print('   y min %.3f  max %.3f  |p99| %.3f' % (out.min(), out.max(), np.percentile(np.abs(out), 99)))
print('   各维 min/max:', np.round(out.reshape(-1, 6).min(0), 2).tolist(), np.round(out.reshape(-1, 6).max(0), 2).tolist())

# 2. u/v 覆盖：深度行里有标注的那些
uvs = []
import pathlib
for f in sorted(pathlib.Path(f'{SH}/student_shards15u').glob('shard_*.npz')):
    zz = np.load(f, allow_pickle=True)
    m = zz['has_depth'].astype(bool) & np.isfinite(zz['uv']).all(1)
    if m.any():
        uvs.append(zz['uv'][m])
UV = np.concatenate(uvs)
print('\n=== 2. 训练/验证深度行的 (u,v) 覆盖（有标注 %d 行）' % len(UV))
for i, name in ((0, 'u'), (1, 'v')):
    v = UV[:, i]
    print(f'   {name}: p5 {np.percentile(v,5):.0f}  p50 {np.median(v):.0f}  p95 {np.percentile(v,95):.0f}  min {v.min():.0f}  max {v.max():.0f}')

# 3. 平移敏感度：把腕部三通道整体平移 ±80 px，看输出变化多少 pulse
d_lo = np.array(ns['delta']['min'], np.float32)
d_hi = np.array(ns['delta']['max'], np.float32)
g_lo, g_hi = ns['grip']['min'], ns['grip']['max']
ORDER = ['2', '3', '4', '5', '6', '1']


def decode(y, s):
    o = np.empty((y.shape[0], y.shape[1], 6), np.float32)
    o[..., :5] = s[:, None, :5] + (y[..., :5] + 1) / 2 * (d_hi - d_lo) + d_lo
    o[..., 5] = (y[..., 5] + 1) / 2 * (g_hi - g_lo) + g_lo
    return o


idx = np.linspace(0, len(x) - 1, 20).astype(int)
base = np.stack([sess.run(None, {iname: x[i][None]})[0][0] for i in idx])
print('\n=== 3. 腕部图像横移 ±80 px 对输出的影响（20 帧）')
for shift in (-80, 0, 80):
    xs = x[idx].copy()
    if shift:
        xs[:, 3:6] = np.roll(xs[:, 3:6], shift, axis=3)
    o = np.stack([sess.run(None, {iname: xs[k][None]})[0][0] for k in range(len(xs))])
    d = np.abs(decode(o, state[idx]) - decode(base, state[idx])).mean(axis=(0, 1)) * 1000
    print(f'   shift {shift:+4d} px  ' + ' '.join(f'ID{a} {v:5.1f}' for a, v in zip(ORDER, d)))
