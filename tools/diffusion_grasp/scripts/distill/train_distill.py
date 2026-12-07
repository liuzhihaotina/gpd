#!/usr/bin/env python3
"""Distil the pi0.5 teacher into a static, Hailo-friendly CNN.

    python3 train_distill.py --shards student_shards --width 64 --epochs 20

Model: Conv-BN-ReLU x7 -> GAP -> FC (Safe structure, no attention, no
dynamic shapes).  Input is 12x160x160 uint8:
    ch 0-2   cam_high RGB
    ch 3-5   wrist RGB
    ch 6-11  state planes, value = round((state_norm + 1) * 127.5)

Normalisation happens inside the graph ((x - 127.5) / 127.5), so both the
training script and the HEF see raw 0-255 bytes.

Loss: 0.5 * MSE(demo) + 0.5 * MSE(teacher), weight 0.7 per pose dim and 1.0
for the gripper dim (the gripper decides grasp/no-grasp, it must not be
washed out by five pose dims).
"""
from __future__ import annotations
import argparse, json, pathlib, time
import numpy as np
import torch
import torch.nn as nn

H, D, S = 10, 6, 160
POSE_W = 0.7
GRIP_W = 1.0


class Safe(nn.Module):
    def __init__(self, width: int = 64, in_ch: int = 15,
                 readout: str = 'gap', k: int = 8):
        super().__init__()
        layers, c = [], in_ch
        for _ in range(7):
            layers += [nn.Conv2d(c, width, 3, stride=2, padding=1),
                       nn.BatchNorm2d(width), nn.ReLU(inplace=True)]
            c = width
        self.body = nn.Sequential(*layers)
        self.readout = readout
        self.ss = SpatialSoftmax(width, k) if readout == 'spatial_softmax' else None
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Linear(2 * k if readout == 'spatial_softmax' else width, H * D)
        featdim = 2 * k if readout == 'spatial_softmax' else width
        self.aux = nn.Linear(featdim, 2)
        self.cls = nn.Linear(featdim, 1)
        self.register_buffer('mean', torch.tensor(127.5))
        self.register_buffer('scale', torch.tensor(127.5))

    def forward(self, x: torch.Tensor, aux: bool = False, cls: bool = False):
        x = (x.float() - self.mean) / self.scale
        f = self.body(x)
        feat = self.ss(f) if self.readout == 'spatial_softmax' else self.pool(f).flatten(1)
        act = self.head(feat).view(-1, H, D)
        if cls:
            return act, self.cls(feat).squeeze(1)
        return (act, self.aux(feat)) if aux else act


class SpatialSoftmax(nn.Module):
    """K 个注意力图 → K 个关键点坐标（soft-argmax），坐标归一化到 [-1, 1]。"""

    def __init__(self, in_ch: int, k: int = 8):
        super().__init__()
        self.k = k
        self.attn = nn.Conv2d(in_ch, k, 1)

    def forward(self, f: torch.Tensor) -> torch.Tensor:
        b, _, h, w = f.shape
        a = self.attn(f).flatten(2)                      # (B,K,HW)
        a = torch.softmax(a, dim=-1)
        xs = torch.linspace(-1, 1, w, device=f.device)
        ys = torch.linspace(-1, 1, h, device=f.device)
        gy, gx = torch.meshgrid(ys, xs, indexing='ij')
        px = (a * gx.flatten()).sum(-1)                  # (B,K)
        py = (a * gy.flatten()).sum(-1)
        return torch.cat([px, py], 1)                    # (B,2K)


class MBV3S(nn.Module):
    """ImageNet MobileNetV3-Small 主干；首层权重按通道复制（12/15 通道输入）。

    readout='gap'            自适应平均池化 + FC（与 Safe 同读出，只换主干）
    readout='spatial_softmax' K 个关键点坐标 + FC（测"位置读出"）
    """

    def __init__(self, width: int = None, in_ch: int = 12, readout: str = 'gap',
                 k: int = 8, pretrained: bool = True):
        super().__init__()
        import torchvision
        m = torchvision.models.mobilenet_v3_small(
            weights='IMAGENET1K_V1' if pretrained else None)
        self.body = m.features
        c = 576
        w3 = self.body[0][0].weight.data.clone()          # (out,3,3,3)
        out, _, kh, kw = w3.shape
        new = torch.zeros(out, in_ch, kh, kw)
        for i in range(in_ch):
            new[:, i] = w3[:, i % 3] / max(1, in_ch // 3)
        new *= 3.0 * max(1, in_ch // 3) / max(1, in_ch) * (in_ch / 3.0) / max(1, in_ch // 3)
        # 上式等价于"复制并保持总能量"：每组 3 通道共享同一权重，幅度按 3/in_ch 缩放
        new = torch.zeros(out, in_ch, kh, kw)
        for i in range(in_ch):
            new[:, i] = w3[:, i % 3] * (3.0 / in_ch)
        self.body[0][0] = nn.Conv2d(in_ch, out, kh, stride=2, padding=1, bias=False)
        self.body[0][0].weight.data = new
        self.readout = readout
        self.ss = SpatialSoftmax(c, k) if readout == 'spatial_softmax' else None
        feat = 2 * k if readout == 'spatial_softmax' else c
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Linear(feat, H * D)
        self.register_buffer('mean', torch.tensor(127.5))
        self.register_buffer('scale', torch.tensor(127.5))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = (x.float() - self.mean) / self.scale
        f = self.body(x)
        if self.readout == 'spatial_softmax':
            h = self.ss(f)
        else:
            h = self.pool(f).flatten(1)
        return self.head(h).view(-1, H, D)


def build_net(backbone: str, width: int, in_ch: int, readout: str, k: int,
              pretrained: bool) -> nn.Module:
    if backbone == 'mbv3s':
        return MBV3S(width, in_ch=in_ch, readout=readout, k=k, pretrained=pretrained)
    return Safe(width, in_ch=in_ch, readout=readout, k=k)


def load_shard(p: pathlib.Path, norm: dict):
    z = np.load(p, allow_pickle=True)
    x6 = z['x']                                     # (N,6,160,160) uint8
    sn = z['state_norm'].astype(np.float32)         # (N,6)
    n = x6.shape[0]
    planes = np.round((sn + 1.0) * 127.5).clip(0, 255).astype(np.uint8)
    imgs = x6 if x6.shape[1] in (6, 9) else x6[:, :6]
    x = np.concatenate([imgs, planes[:, :, None, None].repeat(S, 2).repeat(S, 3)], 1)
    uv = None
    if 'uv' in z.files:
        uv = torch.from_numpy(np.asarray(z['uv'], np.float32))
    return (torch.from_numpy(x), torch.from_numpy(z['y_gt'].astype(np.float32)),
            torch.from_numpy(z['y_te'].astype(np.float32)), uv)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--shards', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/student_shards'))
    ap.add_argument('--width', type=int, default=64)
    ap.add_argument('--epochs', type=int, default=20)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--out', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/ckpt'))
    ap.add_argument('--net', default='safe', choices=('safe', 'mbv3s'),
                    help='safe = 我们自己的 7 层 CNN；mbv3s = ImageNet MobileNetV3-Small')
    ap.add_argument('--readout', default='gap', choices=('gap', 'spatial_softmax'))
    ap.add_argument('--keypoints', type=int, default=8)
    ap.add_argument('--no-pretrained', action='store_true')
    ap.add_argument('--grip-cls', type=float, default=0.0,
                    help='夹爪开/合二分类损失权重（0=关）；标签=示范下一步是否闭合')
    ap.add_argument('--id4-boost', type=float, default=1.0,
                    help='>1 时对 state ID4 高位的行加速采样（应对出分布失败）')
    ap.add_argument('--aux-uv', type=float, default=0.0,
                    help='(u,v) 辅助头权重，0=关闭；坐标归一化到 [0,1]')
    ap.add_argument('--kd', type=float, default=0.5,
                    help='教师损失权重：0=纯 BC，1=纯 KD，0.5=BC+KD')
    ap.add_argument('--holdout-episodes', type=int, default=60,
                    help='按 episode 留出多少个做验证（0=旧的按行随机 5%%）')
    ap.add_argument('--split-seed', type=int, default=0)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    files = sorted(args.shards.glob('shard_*.npz'))
    print(f'{len(files)} shards', flush=True)
    X, Yg, Yt, UV, ST = [], [], [], [], []
    for f in files:
        x, a, b, uv = load_shard(f, {})
        z = np.load(f, allow_pickle=True)
        X.append(x); Yg.append(a); Yt.append(b)
        UV.append(uv if uv is not None else torch.full((len(x), 2), float('nan')))
        ST.append(torch.from_numpy(np.asarray(z['state'], np.float32)))
    X = torch.cat(X); Yg = torch.cat(Yg); Yt = torch.cat(Yt)
    ST = torch.cat(ST)
    UV = torch.cat(UV)
    has_uv = torch.isfinite(UV).all(1)
    print(f'u/v 标注行 {int(has_uv.sum())}/{len(UV)}', flush=True)
    print(f'{len(X)} rows  x={tuple(X.shape)}', flush=True)

    w = torch.full((H, D), POSE_W); w[:, 5] = GRIP_W
    w = w.to(dev)

    in_ch = int(X.shape[1])
    print(f'input channels {in_ch}', flush=True)
    net = build_net(args.net, args.width, in_ch, args.readout, args.keypoints,
                    not args.no_pretrained).to(dev)
    n_par = sum(p.numel() for p in net.parameters())
    opt = torch.optim.AdamW(net.parameters(), lr=args.lr, weight_decay=1e-4)
    steps = max(1, len(X) // args.batch) * args.epochs
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, args.lr, total_steps=steps, pct_start=0.1)

    # episode-level split (guide section 3.4/6): rows of one episode are highly
    # correlated, so a row-level split leaks.  --holdout-episodes picks whole episodes.
    eps = sorted(set(map(str, np.concatenate([np.asarray(np.load(f, allow_pickle=True)['ep'], dtype=str)
                                              for f in files]))))
    n_hold = args.holdout_episodes
    if n_hold > 0:
        rng = np.random.default_rng(args.split_seed)
        hold = set(rng.choice(eps, size=min(n_hold, len(eps)), replace=False).tolist())
        ep_of_row = np.concatenate([np.asarray(np.load(f, allow_pickle=True)['ep'], dtype=str)
                                    for f in files])
        is_val = np.isin(ep_of_row, list(hold))
        val_idx = torch.from_numpy(np.nonzero(is_val)[0])
        tr_idx = torch.from_numpy(np.nonzero(~is_val)[0])
        print(f'episode split: {len(hold)} held-out episodes, {len(val_idx)} val rows, '
              f'{len(tr_idx)} train rows', flush=True)
    else:
        perm = torch.randperm(len(X))
        n_val = max(1, int(0.05 * len(X)))
        val_idx, tr_idx = perm[:n_val], perm[n_val:]
    print(f'params {n_par/1e6:.2f}M  train {len(tr_idx)}  val {len(val_idx)}  steps {steps}', flush=True)

    # ID4 高位过采样：权重只作用于训练集
    row_w = torch.ones(len(X))
    if args.id4_boost > 1.0:
        hi = ST[:, 2] > 0.83                     # pulse/1000，对应 ID4 > 830
        row_w[hi] = args.id4_boost
        print(f'ID4>830 训练行 {int(hi[tr_idx].sum())}/{len(tr_idx)}，权重 {args.id4_boost}', flush=True)

    def batches(idx, bs, shuffle=True):
        if shuffle:
            if args.id4_boost > 1.0:
                p = row_w[idx] / row_w[idx].sum()
                idx = idx[torch.multinomial(p, len(idx), replacement=True)]
            else:
                idx = idx[torch.randperm(len(idx))]
        for i in range(0, len(idx) - bs + 1, bs):
            j = idx[i:i + bs]
            yield (X[j].to(dev), Yg[j].to(dev), Yt[j].to(dev), UV[j].to(dev), ST[j].to(dev))

    best = 1e9
    for ep in range(1, args.epochs + 1):
        net.train(); t0 = time.time(); run = 0.0; nb = 0
        for xb, gb, tb, ub, sb in batches(tr_idx, args.batch):
            if args.aux_uv > 0:
                pred, uv_hat = net(xb, aux=True)
            elif args.grip_cls > 0:
                pred, logit = net(xb, cls=True)
            else:
                pred = net(xb)
            l_gt = (((pred - gb) ** 2) * w).mean()
            l_te = (((pred - tb) ** 2) * w).mean()
            loss = (1.0 - args.kd) * l_gt + args.kd * l_te
            if args.grip_cls > 0:
                # 标签：示范下一步是否在闭合（ID1 相对当前 state 增大 5 pulse 以上）
                lab = ((gb[:, 0, 5] - sb[:, 5]) > 0.005).float()
                l_cls = torch.nn.functional.binary_cross_entropy_with_logits(logit, lab)
                loss = loss + args.grip_cls * l_cls
            if args.aux_uv > 0:
                m = torch.isfinite(ub).all(1)
                if m.any():
                    tgt = torch.stack([ub[m, 0] / 848.0, ub[m, 1] / 480.0], 1)
                    loss = loss + args.aux_uv * (((uv_hat[m] - tgt) ** 2).mean())
            opt.zero_grad(set_to_none=True); loss.backward(); opt.step(); sched.step()
            run += float(loss); nb += 1
        net.eval(); vl = 0.0; vb = 0
        with torch.no_grad():
            for xb, gb, tb, ub, sb in batches(val_idx, args.batch, shuffle=False):
                pred = net(xb)
                vl += float((1.0 - args.kd) * (((pred - gb) ** 2) * w).mean()
                            + args.kd * (((pred - tb) ** 2) * w).mean()); vb += 1
        vl /= max(vb, 1)
        print(f'epoch {ep:2d}/{args.epochs}  train {run/max(nb,1):.4f}  val {vl:.4f}  '
              f'{time.time()-t0:.0f}s', flush=True)
        if vl < best:
            best = vl
            torch.save({'state': net.state_dict(), 'width': args.width, 'in_ch': in_ch,
                        'aux_uv': args.aux_uv,
                        'net': args.net, 'readout': args.readout, 'k': args.keypoints,
                        'val': vl, 'norm': json.loads((args.shards / 'norm_stats.json').read_text())},
                       args.out / f'student_{args.net}_w{args.width}.pt')
            print(f'  saved (val {vl:.4f})', flush=True)
    print('done', flush=True)


if __name__ == '__main__':
    main()
