"""Clean k=1 comparison: w384(15ch) vs w128(12ch BC) vs teacher, same held-out episodes.

k=0 is excluded on purpose: the demo target at k=0 equals the current pose, so its
delta is identically zero and any "error at k=0" only measures distance from the
current pose.

    python3 eval_compare.py
"""
import json
import pathlib

import numpy as np
import torch

from train_distill import build_net, load_shard

ORDER = ['2', '3', '4', '5', '6', '1']
HOLD = 60
SEED = 0


def holdout_eps(shards, n=HOLD, seed=SEED):
    eps = sorted({str(e) for f in sorted(shards.glob('shard_*.npz'))
                  for e in np.load(f, allow_pickle=True)['ep']})
    rng = np.random.default_rng(seed)
    return set(rng.choice(eps, size=min(n, len(eps)), replace=False).tolist())


def gather(shards, hold, ns, only_depth=True):
    X, S, YG, YT = [], [], [], []
    for f in sorted(shards.glob('shard_*.npz')):
        z = np.load(f, allow_pickle=True)
        m = np.array([str(e) in hold for e in z['ep']])
        if only_depth and 'has_depth' in z.files:
            m &= z['has_depth'].astype(bool)
        if not m.any():
            continue
        x, a, b, _uv = load_shard(f, ns)
        idx = torch.from_numpy(np.nonzero(m)[0])
        X.append(x[idx]); YG.append(a[idx]); YT.append(b[idx])
        S.append(torch.from_numpy(np.asarray(z['state'], np.float32))[idx])
    return torch.cat(X), torch.cat(S), torch.cat(YG), torch.cat(YT)


def run_model(ckpt, shards, only_depth=True):
    ck = torch.load(ckpt, map_location='cpu', weights_only=False)
    ns = ck['norm']
    net = build_net(ck.get('net', 'safe'), ck['width'], ck.get('in_ch', 12),
                    ck.get('readout', 'gap'), ck.get('k', 8), False).eval()
    net.load_state_dict(ck['state'], strict=False)
    hold = holdout_eps(shards)
    X, S, YG, YT = gather(shards, hold, ns, only_depth)
    with torch.no_grad():
        P = net(X)
        Pb = net(torch.cat([torch.full_like(X[:, :9], 127), X[:, 9:]], 1)) \
            if X.shape[1] == 15 else net(torch.cat([torch.full_like(X[:, :6], 127), X[:, 6:]], 1))
    lo = torch.tensor(ns['delta']['min'] + [ns['grip']['min']])
    hi = torch.tensor(ns['delta']['max'] + [ns['grip']['max']])

    def dec(y):
        o = torch.empty_like(y)
        o[..., :5] = S[:, None, :5] + (y[..., :5] + 1) / 2 * (hi[:5] - lo[:5]) + lo[:5]
        o[..., 5] = (y[..., 5] + 1) / 2 * (hi[5] - lo[5]) + lo[5]
        return o.numpy() * 1000.0

    return dict(ps=dec(P), pb=dec(Pb), pt=dec(YT), pg=dec(YG), s=S.numpy() * 1000.0)


def metrics(r):
    ps, pt, pg, s = r['ps'], r['pt'], r['pg'], r['s']
    K = slice(1, 6)
    out = {}
    out['学生-示范'] = np.abs(ps[:, K, :5] - pg[:, K, :5]).mean()
    out['教师-示范'] = np.abs(pt[:, K, :5] - pg[:, K, :5]).mean()
    out['学生-教师'] = np.abs(ps[:, K, :5] - pt[:, K, :5]).mean()
    # ID4 方向：k=1 相对当前位姿
    d_s = ps[:, 1, 2] - s[:, 2]
    d_t = pt[:, 1, 2] - s[:, 2]
    out['ID4方向一致'] = (np.sign(d_s) == np.sign(d_t)).mean()
    # 夹爪
    g_s = ps[:, 1, 5] - s[:, 5]
    g_t = pt[:, 1, 5] - s[:, 5]
    out['夹爪方向一致'] = (np.sign(g_s) == np.sign(g_t)).mean()
    opening = g_t < -10
    out['教师张开时学生仍闭合'] = (g_s[opening] > 0).mean() if opening.sum() else float('nan')
    out['图像消融(臂轴)'] = np.abs(r['pb'][:, 1, :5] - ps[:, 1, :5]).mean()
    return out


def main():
    runs = [
        ('w384 深度行(15ch)', '/root/autodl-tmp/sla/distill/ck_base/student_safe_w384.pt',
         pathlib.Path('/root/autodl-tmp/sla/distill/student_shards15')),
        ('w128 12ch 纯BC', '/root/autodl-tmp/sla/distill/ckptBC/student_safe_w128.pt',
         pathlib.Path('/root/autodl-tmp/sla/distill/student_shards12f')),
    ]
    rows = []
    for name, ckpt, shards in runs:
        if not pathlib.Path(ckpt).exists():
            print(f'跳过 {name}（找不到 {ckpt}）')
            continue
        r = run_model(ckpt, shards)
        m = metrics(r)
        rows.append((name, m))
        print(f'{name}: {len(r["ps"])} 行')

    keys = ['学生-示范', '教师-示范', '学生-教师', 'ID4方向一致', '夹爪方向一致',
            '教师张开时学生仍闭合', '图像消融(臂轴)']
    print('\n' + '指标'.ljust(20) + ''.join(n.rjust(20) for n, _ in rows))
    for k in keys:
        line = k.ljust(20)
        for _, m in rows:
            v = m[k]
            line += (f'{v:>19.1f}' if '一致' not in k and '闭合' not in k else f'{v:>19.0%}')
        print(line)
    print('\n（k=1..5 平均；ID4/夹爪方向为 k=1 相对当前位姿；教师张开=教师 ΔID1<-10 pulse）')


if __name__ == '__main__':
    main()
