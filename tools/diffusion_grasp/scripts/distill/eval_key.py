"""Four headline metrics for a student checkpoint, on the held-out depth rows.

  1. student vs demo         (pulse, 6-dim, k=0)
  2. high-ID4 sign agreement (ID4 > 830 rows, sign of the first ID4 delta vs teacher)
  3. gripper direction       (rows where the teacher opens / closes)
  4. grip classifier AUC     (if the checkpoint has the cls head)

    python3 eval_key.py --ckpt ck_xxx/student_safe_w384.pt --shards student_shards15d
"""
import argparse
import json
import pathlib

import numpy as np
import torch

from train_distill import build_net, load_shard

ORDER = ['2', '3', '4', '5', '6', '1']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--shards', default='/root/autodl-tmp/sla/distill/student_shards15d')
    ap.add_argument('--holdout-episodes', type=int, default=60)
    ap.add_argument('--split-seed', type=int, default=0)
    args = ap.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
    ns = ck['norm']
    net = build_net(ck.get('net', 'safe'), ck['width'], ck.get('in_ch', 15),
                    ck.get('readout', 'gap'), ck.get('k', 8), False).to(dev).eval()
    net.load_state_dict(ck['state'])
    has_cls = any(k.startswith('cls.') for k in ck['state'])

    files = sorted(pathlib.Path(args.shards).glob('shard_*.npz'))
    eps = sorted({str(e) for f in files for e in np.load(f, allow_pickle=True)['ep']})
    rng = np.random.default_rng(args.split_seed)
    hold = set(rng.choice(eps, size=min(args.holdout_episodes, len(eps)), replace=False).tolist())

    X, S, YG, YT = [], [], [], []
    for f in files:
        z = np.load(f, allow_pickle=True)
        m = np.array([str(e) in hold for e in z['ep']])
        if not m.any():
            continue
        x, a, b, _uv = load_shard(f, ns)
        X.append(x[torch.from_numpy(m)]); YG.append(a[torch.from_numpy(m)])
        YT.append(b[torch.from_numpy(m)]); S.append(torch.from_numpy(z['state'][m]))
    X = torch.cat(X).to(dev); S = torch.cat(S).to(dev)
    YG = torch.cat(YG); YT = torch.cat(YT)

    with torch.no_grad():
        if has_cls:
            pred, logit = net(X, cls=True)
            p = torch.sigmoid(logit).cpu().numpy()
        else:
            pred = net(X); p = None
    d_lo = torch.tensor(ns['delta']['min'] + [ns['grip']['min']], device=dev)
    d_hi = torch.tensor(ns['delta']['max'] + [ns['grip']['max']], device=dev)

    def dec(y):
        o = torch.empty_like(y)
        o[..., :5] = S[:, None, :5] + (y[..., :5] + 1) / 2 * (d_hi[:5] - d_lo[:5]) + d_lo[:5]
        o[..., 5] = (y[..., 5] + 1) / 2 * (d_hi[5] - d_lo[5]) + d_lo[5]
        return o.cpu().numpy() * 1000.0

    ps, pt, pg = dec(pred), dec(YT.to(dev)), dec(YG.to(dev))
    s = S.cpu().numpy() * 1000.0
    id4 = s[:, 2]

    print(f'rows {len(s)}  ' + (f'grip-cls 版本' if has_cls else '无分类头'))
    K = 1     # k=0 的示范增量恒为 0，用 k=1
    print(f'1. 学生 vs 示范 (k={K})  {np.abs(ps[:, K] - pg[:, K]).mean():6.1f} pulse')

    hi = id4 > 830
    if hi.sum() > 5:
        agree = (np.sign(ps[hi, K, 2] - ps[hi, 0, 2]) == np.sign(pt[hi, K, 2] - pt[hi, 0, 2])).mean()
        print(f'2. ID4>830 方向一致    {agree:6.0%}   (n={int(hi.sum())})')

    closing = (pt[:, 0, 5] - s[:, 5]) > 10
    opening = (pt[:, 0, 5] - s[:, 5]) < -10
    for name, m in (('教师闭合', closing), ('教师张开', opening)):
        if m.sum() < 5:
            continue
        same = (np.sign(ps[m, 0, 5] - s[m, 5]) == np.sign(pt[m, 0, 5] - s[m, 5])).mean()
        print(f'3. {name}行 (n={int(m.sum()):3d})  方向一致 {same:6.0%}  '
              f'学生 {ps[m,0,5].mean()-s[m,5].mean():+6.1f}  教师 {pt[m,0,5].mean()-s[m,5].mean():+6.1f}')
    if p is not None:
        lab = ((pg[:, 0, 5] - s[:, 5]) > 5).astype(float)      # 示范是否闭合
        acc = ((p > 0.5) == (lab > 0.5)).mean()
        print(f'4. 夹爪分类 准确率 {acc:6.0%}  p(close) 均值 {p.mean():.2f}')
        # 用分类器做"开/合"仲裁：p<0.5 时强制张开，否则用回归值
        for name, m in (('教师闭合', closing), ('教师张开', opening)):
            if m.sum() < 5:
                continue
            g = ps[m, 0, 5].copy()
            force_open = p[m] < 0.5
            g[force_open] = np.minimum(g[force_open], s[m, 5][force_open] - 15)
            same = (np.sign(g - s[m, 5]) == np.sign(pt[m, 0, 5] - s[m, 5])).mean()
            print(f'   仲裁后 {name}行  方向一致 {same:6.0%}  （强制张开 {int(force_open.sum())} 行）')


if __name__ == '__main__':
    main()
