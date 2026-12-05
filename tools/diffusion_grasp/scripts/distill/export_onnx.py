#!/usr/bin/env python3
"""Export the student to a Hailo-friendly ONNX and audit the operator set.

    python3 export_onnx.py --ckpt ckpt/student_safe_w64.pt

Contract for the board side:
  input  'images'  uint8  (1, 12, 160, 160)  raw 0-255, normalisation inside
  output 'actions' float32 (1, 10, 6)        normalised 5 delta + absolute grip
Forbidden ops (Hailo parser): If, Loop, Attention, NonMaxSuppression,
GridSample, Einsum, dynamic shape ops.  The export fails loudly if any appear.
"""
from __future__ import annotations
import argparse, json, pathlib
import numpy as np
import torch

from train_distill import build_net, Safe, H, D, S

FORBID = {'If', 'Loop', 'Scan', 'Attention', 'MultiHeadAttention', 'Einsum',
          'NonMaxSuppression', 'GridSample', 'Resize', 'Upsample', 'LSTM', 'GRU'}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/ckpt/student_safe_w64.pt'))
    ap.add_argument('--out', type=pathlib.Path, default=None)
    args = ap.parse_args()

    ck = torch.load(args.ckpt, map_location='cpu', weights_only=False)
    in_ch = int(ck.get('in_ch', 12))
    net = build_net(ck.get('net', 'safe'), ck['width'], in_ch,
                    ck.get('readout', 'gap'), ck.get('k', 8), False).eval()
    net.load_state_dict(ck['state'])
    out = args.out or args.ckpt.with_name(
        f'student_safe_{in_ch}ch_{S}_w{ck["width"]}_innorm.onnx')

    dummy = torch.zeros(1, in_ch, S, S, dtype=torch.uint8)
    torch.onnx.export(net, dummy, str(out), input_names=['images'], output_names=['actions'],
                      opset_version=13, do_constant_folding=True, dynamo=False)
    print(f'{out}  {out.stat().st_size/1e6:.2f} MB')

    try:
        import onnx
    except ImportError:
        print('onnx 未安装，跳过算子审计'); return
    m = onnx.load(str(out))
    onnx.checker.check_model(m)
    ops = sorted({n.op_type for n in m.graph.node})
    print('算子:', ops)
    bad = sorted(set(ops) & FORBID)
    if bad:
        raise SystemExit(f'!! 禁用算子: {bad}')
    ins = [(i.name, [d.dim_value or d.dim_param for d in i.type.tensor_type.shape.dim])
           for i in m.graph.input]
    print('输入:', ins)

    try:
        import onnxruntime as ort
    except ImportError:
        print('onnxruntime 未安装，跳过数值对拍'); return
    rng = np.random.default_rng(0)
    x = rng.integers(0, 256, size=(2, 12, S, S), dtype=np.uint8)
    ref = net(torch.from_numpy(x)).detach().numpy()
    got = ort.InferenceSession(str(out)).run(None, {'images': x})[0]
    print('onnx vs torch 最大差', float(np.abs(ref - got).max()))


if __name__ == '__main__':
    main()
