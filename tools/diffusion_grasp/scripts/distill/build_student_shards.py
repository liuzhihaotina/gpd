#!/usr/bin/env python3
"""Build the distilled-student dataset from teacher labels + recorded actions.

Input (server):
  --labels   distill/labels/*.npz     frames(T,) state(T,6) action(T,10,6) action_gt(T,10,6)
  --episodes data/episodes/<ep>/      steps.jsonl + frames/

IMPORTANT: the npz `action_gt` is NOT the demonstration action.  The label
script fills it with `np.repeat(current_pose, H)` (a placeholder).  The real
ground-truth action must be rebuilt from steps.jsonl `axes` at t+k (clamped at
the episode end), which is what this script does.

Output:
  --out/shard_*.npz   one shard per --shard-size rows:
      x          uint8   (N, 6, S, S)   cam_high RGB + wrist RGB, S=160
      state      float32 (N, 6)         raw pulse/1000, order 2,3,4,5,6,1
      state_norm float32 (N, 6)         (s-min)/(max-min)*2-1
      y_gt       float32 (N, 10, 6)     normalised target (5 delta + abs gripper)
      y_te       float32 (N, 10, 6)     same layout, teacher
      ep         object  (N,)           episode id
      frame      int32   (N,)           frame stem
  --out/norm_stats.json   q01/q99 per dim (state / delta / grip) + input_norm

The 6 state planes are constant per row, so they are not stored; the training
script expands 6 -> 12 channels with  plane = round((norm + 1) * 127.5).
"""
from __future__ import annotations
import argparse, json, pathlib
import numpy as np
from PIL import Image

ORDER = ('2', '3', '4', '5', '6', '1')
H = 10


def load_rgb(p: pathlib.Path, size: int) -> np.ndarray:
    im = Image.open(p).convert('RGB')
    if im.size != (size, size):
        im = im.resize((size, size), Image.BILINEAR)
    return np.asarray(im, np.uint8)


def ep_uv(episodes: pathlib.Path, eid: str) -> dict:
    """{frame_stem: (u, v)} from detections.jsonl; only rows that carry u/v."""
    out = {}
    p = episodes / eid / 'detections.jsonl'
    if not p.exists():
        return out
    for line in p.read_text().splitlines():
        try:
            d = json.loads(line)
        except json.JSONDecodeError:
            continue
        f = d.get('features') or {}
        if f.get('u') is None or f.get('v') is None:
            continue
        stem = pathlib.Path(str(d.get('frame', ''))).stem
        out[stem] = (float(f['u']), float(f['v']))
    return out


def ep_steps(episodes: pathlib.Path, eid: str):
    p = episodes / eid / 'steps.jsonl'
    steps = [json.loads(l) for l in p.read_text().splitlines() if l.strip()]
    axes = np.array([[float(s['axes'][k]) / 1000.0 for k in ORDER] for s in steps], np.float32)
    return steps, axes


def gt_chunk(axes: np.ndarray, t: int) -> np.ndarray:
    """(H,6) absolute demo pose for control steps t..t+H-1, clamped at the end."""
    idx = np.minimum(np.arange(t, t + H), len(axes) - 1)
    return axes[idx]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--labels', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/labels'))
    ap.add_argument('--episodes', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/data/episodes'))
    ap.add_argument('--out', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/student_shards'))
    ap.add_argument('--size', type=int, default=160)
    ap.add_argument('--shard-size', type=int, default=500)
    ap.add_argument('--history', type=int, default=1,
                    help='>1 时把最近 N 帧的图像通道并排放进 x（帧数=1 表示现状）')
    ap.add_argument('--with-uv', action='store_true',
                    help='每行带物体像素 (u,v)，缺检测记 NaN（辅助头用）')
    ap.add_argument('--with-depth-flag', action='store_true',
                    help='只加一列 has_depth（不增加图像通道），用于同口径子集评估')
    ap.add_argument('--with-slot3', action='store_true',
                    help='第 3 个图像槽（教师当时看的那张：有深度就是深度编码，否则腕图副本）')

    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    eps = sorted(p.stem for p in args.labels.glob('*.npz'))
    print(f'{len(eps)} episodes', flush=True)

    # ---- pass 1: norm stats from the REAL demo actions ----------------------
    states, deltas, grips = [], [], []
    for eid in eps:
        z = np.load(args.labels / f'{eid}.npz')
        _, ax = ep_steps(args.episodes, eid)
        s = z['state']
        states.append(s)
        for t in range(len(s)):
            g = gt_chunk(ax, t)
            deltas.append(g[:, :5] - s[t, :5])
            grips.append(g[:, 5])
    S = np.concatenate(states, 0).astype(np.float64)
    D = np.concatenate(deltas, 0).astype(np.float64)
    G = np.concatenate(grips, 0).reshape(-1, 1).astype(np.float64)
    q = lambda a: (np.quantile(a, 0.01, axis=0), np.quantile(a, 0.99, axis=0))
    s_lo, s_hi = q(S)
    d_lo, d_hi = q(D)
    g_lo, g_hi = q(G)

    def norm_target(abs_a: np.ndarray, s: np.ndarray) -> np.ndarray:
        out = np.empty((abs_a.shape[0], 6), np.float32)
        out[:, :5] = (abs_a[:, :5] - s[None, :5] - d_lo) / np.maximum(d_hi - d_lo, 1e-6) * 2 - 1
        out[:, 5] = (abs_a[:, 5] - g_lo[0]) / max(float(g_hi[0] - g_lo[0]), 1e-6) * 2 - 1
        return out

    stats = {
        'order': list(ORDER), 'horizon': H, 'size': args.size,
        'state': {'min': s_lo.tolist(), 'max': s_hi.tolist()},
        'delta': {'min': d_lo.tolist(), 'max': d_hi.tolist()},
        'grip': {'min': float(g_lo[0]), 'max': float(g_hi[0])},
        'input_norm': {'scale': 1 / 127.5, 'bias': -1.0},
        'rows': int(S.shape[0]),
    }
    (args.out / 'norm_stats.json').write_text(json.dumps(stats, indent=1))
    print('norm_stats.json: state', np.round(s_lo, 3).tolist(), '->', np.round(s_hi, 3).tolist(), flush=True)
    print('                 delta', np.round(d_lo, 3).tolist(), '->', np.round(d_hi, 3).tolist(), flush=True)
    print('                 grip ', round(float(g_lo[0]), 3), '->', round(float(g_hi[0]), 3), flush=True)

    lo = np.concatenate([s_lo[:5], g_lo])
    hi = np.concatenate([s_hi[:5], g_hi])

    # ---- pass 2: rows -------------------------------------------------------
    buf = {k: [] for k in ('x', 'state', 'state_norm', 'y_gt', 'y_te', 'ep', 'frame')}
    if args.with_slot3 or args.with_depth_flag:
        buf['has_depth'] = []
    if args.with_uv:
        buf['uv'] = []
    buf_keys = list(buf)
    buf = {k: [] for k in buf_keys}

    def reset():
        return {k: [] for k in buf_keys}
    n_shard = 0
    total = 0

    def flush():
        nonlocal buf, n_shard
        if not buf['x']:
            return
        out = {k: (np.asarray(v, dtype=object) if k == 'ep' else np.asarray(v))
               for k, v in buf.items()}
        p = args.out / f'shard_{n_shard:04d}.npz'
        np.savez_compressed(p, **out)
        print(f'  {p.name}: {len(buf["x"])} rows', flush=True)
        n_shard += 1
        buf = reset()

    for i, eid in enumerate(eps):
        z = np.load(args.labels / f'{eid}.npz')
        steps, ax = ep_steps(args.episodes, eid)
        uvm = ep_uv(args.episodes, eid) if args.with_uv else {}
        hist = []
        # 物体在整集里不动：只有首帧带检测时，把那一对 (u,v) 复制到全集的帧上
        uv_default = (float(np.median([v[0] for v in uvm.values()])),
                      float(np.median([v[1] for v in uvm.values()]))) if uvm else None
        fr = args.episodes / eid / 'frames'
        # z['frames'] holds the frame STEM (some episodes start at 001) -> the
        # row order is positional, do not index steps with it.
        for j in range(min(len(steps), len(z['state']))):
            st = steps[j]
            high = fr / (st.get('frame_ext') or st['frame'])
            wrist = fr / st['frame']
            if not high.exists():
                continue
            s = z['state'][j].astype(np.float32)
            g = gt_chunk(ax, j)
            imgs = [load_rgb(high, args.size).transpose(2, 0, 1),
                    load_rgb(wrist, args.size).transpose(2, 0, 1)]
            has_d = 0
            if args.with_slot3 or args.with_depth_flag:
                stem = pathlib.Path(st['frame']).stem
                slot3 = wrist
                for suf in ('_depth_rgb.png', '_depth_rgb.jpg'):
                    cand = fr / f'{stem}{suf}'
                    if cand.exists():
                        slot3, has_d = cand, 1
                        break
                if args.with_slot3:
                    imgs.append(load_rgb(slot3, args.size).transpose(2, 0, 1))
            if args.history > 1:
                hist.append(np.concatenate(imgs, 0))
                while len(hist) < args.history:
                    hist.insert(0, hist[0])
                x = np.concatenate(hist[-args.history:], 0)
            else:
                x = np.concatenate(imgs, 0)
            buf['x'].append(x)
            buf['state'].append(s)
            buf['state_norm'].append(((s - lo) / np.maximum(hi - lo, 1e-6) * 2 - 1).astype(np.float32))
            buf['y_gt'].append(norm_target(g, s))
            buf['y_te'].append(norm_target(z['action'][j].astype(np.float32), s))
            buf['ep'].append(eid)
            buf['frame'].append(z['frames'][j])
            if args.with_slot3 or args.with_depth_flag:
                buf['has_depth'].append(has_d)
            if args.with_uv:
                uv = uvm.get(pathlib.Path(st['frame']).stem, uv_default)
                buf['uv'].append(uv if uv else (np.nan, np.nan))
            total += 1
            if len(buf['x']) >= args.shard_size:
                flush()
        if i % 100 == 0:
            print(f'{i}/{len(eps)} {eid} rows={total}', flush=True)
    flush()
    stats['rows_written'] = total
    (args.out / 'norm_stats.json').write_text(json.dumps(stats, indent=1))
    print(f'done: {total} rows, {n_shard} shards -> {args.out}', flush=True)


if __name__ == '__main__':
    main()
