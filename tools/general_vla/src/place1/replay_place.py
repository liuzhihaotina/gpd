#!/usr/bin/env python3
"""Offline replay gate: saved place1 val frames -> live websocket policy -> compare next action."""
from __future__ import annotations
import argparse, json, sys, time
from pathlib import Path
import av
import numpy as np
import pyarrow.parquet as pq

HERE = Path(__file__).resolve().parent
WS = HERE.parents[3]
DG = WS / 'tools/diffusion_grasp'
sys.path.insert(0, str(HERE))
import run_place as rp

PROMPT = 'put the red block on the left side of the green block'
CAMS = ('cam_high', 'cam_left_wrist', 'cam_right_wrist')


def decode(path):
    with av.open(str(path)) as clip:
        clip.streams.video[0].thread_count = 1
        return np.stack([f.to_ndarray(format='rgb24') for f in clip.decode(video=0)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--server', default='127.0.0.1:18002')
    ap.add_argument('--data', type=Path, default=WS / 'tools/general_vla/log/place1_export/val')
    ap.add_argument('--episode', type=int, default=0)
    ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    root = args.data
    eps = [json.loads(x) for x in (root/'meta/episodes.jsonl').read_text().splitlines() if x.strip()]
    if args.episode >= len(eps):
        raise SystemExit(f'episode {args.episode} out of range {len(eps)}')
    info = eps[args.episode]
    i = args.episode
    par = pq.read_table(root/'data/chunk-000'/f'episode_{i:06d}.parquet')
    state = np.asarray(par['observation.state'].to_pylist(), np.float32)
    action = np.asarray(par['action'].to_pylist(), np.float32)
    cams = {c: decode(root/'videos/chunk-000'/f'observation.images.{c}'/f'episode_{i:06d}.mp4') for c in CAMS}
    n = len(state)
    assert all(len(cams[c]) == n for c in CAMS)
    host, _, port = args.server.partition(':')
    remote = rp.rv.open_remote(host, int(port), timeout_s=120.0)
    # warmup valid shapes
    try:
        remote.infer({'images': {c: np.zeros((400,640,3), np.uint8) for c in CAMS},
                      'joint_state': np.zeros(6, np.float32), 'prompt': 'warmup'})
    except Exception as exc:
        print('warmup', type(exc).__name__, exc, flush=True)
    rows = []
    t0 = time.time()
    for t in range(0, n, max(1, args.stride)):
        obs = {'images': {c: cams[c][t] for c in CAMS},
               'joint_state': state[t].astype(np.float32), 'prompt': PROMPT}
        out = remote.infer(obs)
        pred = np.asarray(out['actions'], dtype=np.float64)[0, :6] * 1000.0
        truth = action[t].astype(np.float64) * 1000.0
        err = np.abs(pred - truth)
        rows.append({'t': t, 'pred': pred.tolist(), 'truth': truth.tolist(), 'mae': float(err.mean())})
        if t % max(1, 5*args.stride) == 0:
            print(f't={t:3d}/{n} pred={np.round(pred,1)} truth={np.round(truth,1)} mae={err.mean():.1f}', flush=True)
    a = np.array([r['pred'] for r in rows]); b = np.array([r['truth'] for r in rows])
    summary = {'episode': i, 'frames': len(rows), 'mae_pulse': float(np.abs(a-b).mean()),
               'dim_mae': {k: float(np.abs(a[:,j]-b[:,j]).mean()) for j,k in enumerate(('ID2','ID3','ID4','ID5','ID6','ID1'))},
               'elapsed_s': round(time.time()-t0,2), 'server': args.server}
    print('SUMMARY', json.dumps(summary), flush=True)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({'summary': summary, 'rows': rows}, indent=1))


if __name__ == '__main__':
    main()
