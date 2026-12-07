"""teacher vs student, offline, CPU only.

Answers "where does the student fall short" with four measurements on the same rows:
  1. per-dimension / per-horizon gap (student vs teacher, both vs demo)
  2. the gap as a function of how far the state is out of distribution (ID4 deciles)
  3. gripper: on rows where the teacher is closing, does the student close earlier?
  4. image ablation: blank the image channels - how much of the output survives?
     (a large survival means the policy is mostly a state->action map)

    python3 diag_teacher_student.py --onnx w384_depthonly_15ch.onnx --shards student_shards15
"""
import argparse
import json
import pathlib

import numpy as np
import onnxruntime as ort

SH = pathlib.Path('/root/autodl-tmp/sla/distill')
ORDER = ['2', '3', '4', '5', '6', '1']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--onnx', default=str(SH / 'ck_final_w384/student_safe_15ch_160_w384_innorm.onnx'))
    ap.add_argument('--shards', default=str(SH / 'student_shards15'))
    ap.add_argument('--norm', default=str(SH / 'student_shards15/norm_stats.json'))
    ap.add_argument('--stride', type=int, default=2)
    ap.add_argument('--holdout', type=int, default=60)
    args = ap.parse_args()

    ns = json.load(open(args.norm))
    d_lo = np.array(ns['delta']['min'], np.float32)
    d_hi = np.array(ns['delta']['max'], np.float32)
    g_lo, g_hi = ns['grip']['min'], ns['grip']['max']

    def decode(y, state):
        o = np.empty((len(y), y.shape[1], 6), np.float32)
        o[..., :5] = state[:, None, :5] + (y[..., :5] + 1) / 2 * (d_hi - d_lo) + d_lo
        o[..., 5] = (y[..., 5] + 1) / 2 * (g_hi - g_lo) + g_lo
        return o

    files = sorted(pathlib.Path(args.shards).glob('shard_*.npz'))
    eps = sorted({str(e) for f in files for e in np.load(f, allow_pickle=True)['ep']})
    rng = np.random.default_rng(0)
    hold = set(rng.choice(eps, size=min(args.holdout, len(eps)), replace=False).tolist())

    X, S, YG, YT = [], [], [], []
    for f in files:
        z = np.load(f, allow_pickle=True)
        keep = np.array([str(e) in hold for e in z['ep']])
        if not keep.any():
            continue
        idx = np.nonzero(keep)[0][::args.stride]
        x9 = z['x'][idx]
        sn = z['state_norm'][idx]
        planes = np.round((sn + 1) * 127.5).clip(0, 255).astype(np.uint8)[:, :, None, None]
        planes = np.broadcast_to(planes, (len(idx), 6, 160, 160))
        X.append(np.concatenate([x9, planes], 1).astype(np.uint8))
        S.append(z['state'][idx])
        YG.append(z['y_gt'][idx])
        YT.append(z['y_te'][idx])
    X = np.concatenate(X); S = np.concatenate(S)
    YG = np.concatenate(YG); YT = np.concatenate(YT)
    print(f'rows {len(X)}  x {X.shape}')

    sess = ort.InferenceSession(args.onnx, providers=['CPUExecutionProvider'])
    iname = sess.get_inputs()[0].name

    def run(xx):
        # 导出的图 batch 固定为 1，逐行跑
        return np.concatenate([sess.run(None, {iname: xx[i][None]})[0] for i in range(len(xx))])

    P = run(X)
    ps, pt, pg = decode(P, S), decode(YT, S), decode(YG, S)

    K = 1        # k=0 的示范增量恒为 0（delta 定义），必须用 k>=1
    print(f'\n== 1. 逐维 MAE（pulse，k={K} 那一步；k=0 的示范增量为 0，无意义）')
    print('       ' + ''.join(f'{a:>8s}' for a in ORDER) + f"{'均值':>9s}")
    for name, a, b in (('学生 vs 教师', ps[:, K], pt[:, K]),
                       ('学生 vs 示范', ps[:, K], pg[:, K]),
                       ('教师 vs 示范', pt[:, K], pg[:, K])):
        e = np.abs(a - b).mean(0) * 1000
        print(f'{name:<10}' + ''.join(f'{v:8.1f}' for v in e) + f'{e.mean():9.1f}')

    print('\n== 2. 按 ID4 分位（出分布程度）看差距')
    id4 = S[:, 2] * 1000.0      # pulses
    qs = np.percentile(id4, [50, 80, 95, 99])
    bins = [(-np.inf, qs[0]), (qs[0], qs[1]), (qs[1], qs[2]), (qs[2], qs[3]), (qs[3], np.inf)]
    print(f"ID4 分位(pulse): p50 {qs[0]:.0f}  p80 {qs[1]:.0f}  p95 {qs[2]:.0f}  p99 {qs[3]:.0f}")
    print(f"{'ID4 区间':<22}{'行数':>6}{'学生-教师':>10}{'教师-示范':>10}{'学生-示范':>10}{'ID4 方向一致':>14}")
    for lo, hi in bins:
        m = (id4 >= lo) & (id4 < hi)
        if m.sum() < 10:
            continue
        e_st = np.abs(ps[m, K] - pt[m, K]).mean() * 1000
        e_tg = np.abs(pt[m, K] - pg[m, K]).mean() * 1000
        e_sg = np.abs(ps[m, K] - pg[m, K]).mean() * 1000
        # 第一步的 ID4 增量方向是否与教师一致
        ds = ps[m, K, 2] - ps[m, 0, 2]
        dt = pt[m, K, 2] - pt[m, 0, 2]
        agree = np.mean(np.sign(ds) == np.sign(dt))
        lab = (f'{lo:.0f}-{hi:.0f}' if np.isfinite(lo) and np.isfinite(hi) else
               (f'<{hi:.0f}' if not np.isfinite(lo) else f'>{lo:.0f}'))
        print(f'{lab:<22}{int(m.sum()):>6}{e_st:>10.1f}{e_tg:>10.1f}'
              f'{e_sg:>10.1f}{agree:>13.0%}')

    print('\n== 3. 夹爪：教师开始闭合的行，学生是否更早闭合')
    g0_gt = pg[:, 0, 5]
    closing = (pt[:, 0, 5] - S[:, 5]) > 0.01          # 教师第一步就在闭合（pulse/1000 单位）
    open_gt = (pt[:, 0, 5] - S[:, 5]) < -0.01
    for name, m in (('教师在闭合', closing), ('教师在张开', open_gt)):
        if m.sum() < 10:
            continue
        d_s = (ps[m, 0, 5] - S[m, 5]) * 1000
        d_t = (pt[m, 0, 5] - S[m, 5]) * 1000
        same = np.mean(np.sign(d_s) == np.sign(d_t))
        print(f'{name}: {int(m.sum())} 行  学生动作 {d_s.mean():+6.1f} pulse  '
              f'教师 {d_t.mean():+6.1f}  方向一致 {same:.0%}')

    print('\n== 4. 图像消融：把图像通道置 127，输出还剩多少')
    Xb = X.copy()
    Xb[:, :9] = 127
    Pb = run(Xb)
    pb = decode(Pb, S)
    delta = np.abs(pb[:, K] - ps[:, K]).mean(0) * 1000
    print('       ' + ''.join(f'{a:>8s}' for a in ORDER) + f"{'均值':>9s}")
    print('Δ输出  ' + ''.join(f'{v:8.1f}' for v in delta) + f'{delta.mean():9.1f}')
    print(f'（对照：学生 vs 教师的差距均值 {np.abs(ps[:, K] - pt[:, K]).mean() * 1000:.1f} pulse）')


if __name__ == '__main__':
    main()
