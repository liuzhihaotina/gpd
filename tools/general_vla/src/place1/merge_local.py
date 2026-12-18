#!/usr/bin/env python3
"""Merge place1 trainable weights (bf16) onto the local ours20a full base; verify shapes."""
from __future__ import annotations
import sys
from pathlib import Path
import numpy as np
import orbax.checkpoint as ocp

DG = Path('/home/dir/ws/tools/diffusion_grasp')
sys.path.insert(0, str(DG / 'third_party/SLA/src'))
from openpi.models import model as om  # noqa: E402

base = Path('/home/dir/ws/tools/diffusion_grasp/models/ours20a_29999/params')
tr_path = Path('/home/dir/models/place1_2000/trainable_bf16')
out = Path('/home/dir/models/place1_2000/params')

def merge(a, b, path=''):
    if isinstance(b, dict):
        for k, v in b.items():
            if k not in a:
                raise KeyError(f'missing local base key {path}/{k}')
            merge(a[k], v, f'{path}/{k}')
    else:
        if tuple(np.asarray(a).shape) != tuple(np.asarray(b).shape):
            raise ValueError(f'shape mismatch {path}: {np.asarray(a).shape} vs {np.asarray(b).shape}')
        a[...] = b

def main():
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} already populated')
    print('loading base', base, flush=True)
    full = om.restore_params(base, restore_type=np.ndarray)
    print('loading trainable', tr_path, flush=True)
    tr = om.restore_params(tr_path, restore_type=np.ndarray)
    merge(full, tr)
    print('merged; saving', out, flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    with ocp.PyTreeCheckpointer() as saver:
        saver.save(out, args=ocp.args.PyTreeSave({'params': full}))
    print('DONE', out, flush=True)

if __name__ == '__main__':
    main()
