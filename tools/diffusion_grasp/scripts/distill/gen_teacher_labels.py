#!/usr/bin/env python3
"""生成蒸馏用 teacher 标签：labels/<episode_id>.npz

    python3 gen_teacher_labels.py --limit 100 --out /root/autodl-tmp/sla/distill/labels

teacher = 已起的 serve_policy（默认 localhost:8000），obs 与真机推理一致：
  cam_high  = 外视角 jpg
  left_wrist= 腕部 jpg
  right_wrist = 该帧有深度就放深度编码图，否则腕部（与训练时槽位语义一致）
输出每集：
  frames(T,) state(T,6) action(T,10,6) action_gt(T,10,6)
  action 是 teacher 的绝对位姿（pulse/1000），action_gt 是录制的绝对位姿
"""
from __future__ import annotations
import argparse, json, pathlib, sys, time
import numpy as np
from PIL import Image

sys.path.insert(0, '/root/sla/SLA/packages/openpi-client/src')
from openpi_client.websocket_client_policy import WebsocketClientPolicy  # noqa: E402

ORDER = ('2', '3', '4', '5', '6', '1')
H = 10


def obs_of(ep: pathlib.Path, step: dict):
    fr = ep / 'frames'
    high = fr / (step.get('frame_ext') or step['frame'])
    wrist = fr / step['frame']
    slot3 = wrist
    stem = pathlib.Path(step['frame']).stem
    for suf in ('_depth_rgb.png', '_depth_rgb.jpg'):
        p = fr / f'{stem}{suf}'
        if p.exists():
            slot3 = p
            break
    load = lambda p: np.asarray(Image.open(p).convert('RGB'))
    return {
        'images': {'cam_high': load(high), 'cam_left_wrist': load(wrist),
                   'cam_right_wrist': load(slot3)},
        'joint_state': np.array([float(step['axes'][k]) / 1000.0 for k in ORDER], np.float32),
        'prompt': 'grasp the object on the table',
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', type=pathlib.Path, default=pathlib.Path('/root/autodl-tmp/sla/data/episodes'))
    ap.add_argument('--out', type=pathlib.Path, default=pathlib.Path('/root/autodl-tmp/sla/distill/labels'))
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--limit', type=int, default=0, help='只跑前 N 集（0=全部，测速用）')
    ap.add_argument('--horizon', type=int, default=H)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    import csv
    rows = list(csv.DictReader(open(args.data / 'index.csv')))
    if args.limit:
        rows = rows[:args.limit]

    cli = WebsocketClientPolicy(args.host, args.port)
    cli._ws.socket.settimeout(120)
    t_all = time.time(); n_rows = 0
    skipped = 0
    for k, r in enumerate(rows):
        ep = args.data / r['id']
        if (args.out / f"{r['id']}.npz").exists():
            skipped += 1          # 断点续跑：已生成的集直接跳过（顺序变了也不会重算）
            continue
        if not ep.is_dir():
            continue
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        frames, states, acts, gts = [], [], [], []
        for s in steps:
            out = cli.infer(obs_of(ep, s))
            a = np.asarray(out['actions'], np.float32)[: args.horizon]     # (H,6)
            gt = np.array([float(s['axes'][x]) / 1000.0 for x in ORDER], np.float32)
            frames.append(int(pathlib.Path(s['frame']).stem))
            states.append(np.array([float(s['axes'][x]) / 1000.0 for x in ORDER], np.float32))
            acts.append(a)
            gts.append(np.repeat(gt[None], args.horizon, axis=0))
            n_rows += 1
        np.savez_compressed(args.out / f"{r['id']}.npz",
                            frames=np.array(frames, np.int32), state=np.stack(states),
                            action=np.stack(acts), action_gt=np.stack(gts),
                            meta=np.array(json.dumps({'teacher': 'served', 'H': args.horizon})))
        if (k + 1) % 20 == 0:
            el = time.time() - t_all
            print(f'  {k+1}/{len(rows)} 集  {n_rows} 行  {el/60:.1f} 分钟  '
                  f'{el/max(n_rows,1)*1000:.0f} ms/行', flush=True)
    el = time.time() - t_all
    print(f'完成 {len(rows) - skipped} 集（跳过已存在 {skipped}） / {n_rows} 行，'
          f'用时 {el/60:.1f} 分钟，{el/max(n_rows,1)*1000:.0f} ms/行')


if __name__ == '__main__':
    main()
