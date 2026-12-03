#!/usr/bin/env python3
"""int8 quantisation rehearsal for the student (before the Hailo compile).

Hailo quantises to int8 with per-tensor activation scales and per-channel
weight scales.  This script fakes exactly that in PyTorch: BatchNorm is folded
into the convolutions (as the ONNX export already does), the activation ranges
are calibrated on a slice of the training distribution, then the QDQ model is
compared against fp32 in pulses:

    QDQ   - fp32      quantisation damage
    QDQ   - teacher   what the robot will actually see
"""
from __future__ import annotations
import argparse
import numpy as np
import torch

from train_distill import Safe, load_shard, H, D
from eval_distill import denorm, NAMES


def fq(x: torch.Tensor, scale: float) -> torch.Tensor:
    return torch.clamp(torch.round(x / scale), -127, 127) * scale


def wq(w: torch.Tensor) -> torch.Tensor:
    dims = (1, 2, 3) if w.dim() == 4 else (1,)
    s = (w.abs().amax(dim=dims, keepdim=True) / 127.0).clamp_min(1e-8)
    return fq(w, s)


def fold(net: Safe):
    """[(w, b), ...] with BN folded in, ReLU applied after each conv."""
    out, w, b = [], None, None
    for m in net.body:
        if isinstance(m, torch.nn.Conv2d):
            w, b = m.weight.detach().clone(), m.bias.detach().clone()
        elif isinstance(m, torch.nn.BatchNorm2d):
            g = m.weight.detach() / torch.sqrt(m.running_var + m.eps)
            w = w * g[:, None, None, None]
            b = (b - m.running_mean) * g + m.bias.detach()
        elif isinstance(m, torch.nn.ReLU):
            out.append((w, b))
    return out


def forward(x, net, layers, act=None):
    """x uint8 -> normalised (N,10,6); collects per-stage max|y| when act is a list."""
    h = (x.float() - net.mean) / net.scale
    if act is not None:
        act[0] = max(act.get(0, 0.0), float(h.abs().max()))
    for i, (w, b) in enumerate(layers):
        h = torch.relu(torch.nn.functional.conv2d(h, wq(w) if act is not None else w, b,
                                                  stride=2, padding=1))
        if act is not None:
            act[i + 1] = max(act.get(i + 1, 1e-8), float(h.abs().max()))
    h = net.pool(h).flatten(1)
    w, b = net.head.weight, net.head.bias
    h = torch.nn.functional.linear(h, wq(w) if act is not None else w, b)
    return h.view(-1, H, D)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', default='/root/autodl-tmp/sla/distill/ckpt/student_safe_w64.pt')
    ap.add_argument('--shards', default='/root/autodl-tmp/sla/distill/student_shards')
    ap.add_argument('--calib-shards', type=int, default=3)
    args = ap.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    import pathlib
    ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
    ns = ck['norm']
    net = Safe(ck['width']).to(dev).eval()
    net.load_state_dict(ck['state'])
    layers = [(w.to(dev), b.to(dev)) for w, b in fold(net)]

    files = sorted(pathlib.Path(args.shards).glob('shard_*.npz'))
    Xc = torch.cat([load_shard(f, ns)[0] for f in files[:args.calib_shards]])
    Xv = torch.cat([load_shard(f, ns)[0][::20] for f in files])
    Yt = torch.cat([load_shard(f, ns)[2][::20] for f in files]).numpy()

    act = {}
    with torch.no_grad():
        for i in range(0, len(Xc), 64):
            forward(Xc[i:i + 64].to(dev), net, layers, act)
    act = {k: max(v, 1e-6) for k, v in act.items()}
    print('激活 scale（按层）:', [round(act[i] / 127, 3) for i in sorted(act)][:8])

    with torch.no_grad():
        P32 = forward(Xv.to(dev), net, layers).cpu().numpy()
        P8 = forward(Xv.to(dev), net, layers, act).cpu().numpy()
    pg, pt, gt = denorm(P32, ns), denorm(P8, ns), denorm(Yt, ns)
    print(f'\n{len(Xv)} 验证行  width {ck["width"]}')
    print(f"{'指标':<18}" + ''.join(f'{n:>8s}' for n in NAMES) + f"{'均值':>8s}")
    for name, e in (('QDQ - fp32', np.abs(pt - pg)), ('QDQ - teacher', np.abs(pt - gt)),
                    ('fp32 - teacher', np.abs(pg - gt))):
        per = e.reshape(-1, D).mean(0) * 1000
        print(f'{name:<18}' + ''.join(f'{v:8.1f}' for v in per) + f'{per.mean():8.1f}')
    thr = (ns['grip']['min'] + ns['grip']['max']) / 2
    for name, a in (('fp32', pg), ('QDQ', pt)):
        print(f'{name} 夹爪开合一致率 {((a[..., :, 5] > thr) == (gt[..., :, 5] > thr)).mean():.1%}')


if __name__ == '__main__':
    main()
