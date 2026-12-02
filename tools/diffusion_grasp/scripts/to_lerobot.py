#!/usr/bin/env python3
"""Convert diffusion_grasp episodes to a LeRobot v2.1 dataset for SLA / π0.5.

Layout (verified against haofuly/SLA_real_world_demo):
    <out>/meta/{info.json,episodes.jsonl,tasks.jsonl,episodes_stats.jsonl}
    <out>/data/chunk-000/episode_000000.parquet
    <out>/videos/chunk-000/<video_key>/episode_000000.mp4

State/action layout (6 dims, pulses / 1000):
    [ID2, ID3, ID4, ID5, ID6, ID1]      # 5 joints + gripper (ID1: larger = more closed)

The SLA repo's Piper config expects a bimanual 14-dim Piper; this converter writes the
6-dim single-arm layout that `single_arm_policy.py` reads. Delta actions are generated
later by openpi's DeltaActions transform, so the stored action is the ABSOLUTE pose after
the move (axes + delta), as in the demo dataset.

Run inside the SLA venv (needs pyarrow, imageio, imageio-ffmpeg):
    python3 to_lerobot.py --data /ws/tools/diffusion_grasp/data/episodes \
        --out /root/autodl-tmp/sla/data/ours_lerobot --fps 30
"""
from __future__ import annotations

import argparse
import csv
import json
import shutil
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

ORDER = ('2', '3', '4', '5', '6', '1')          # state/action order
FEATURE_NAMES = ['ID2.joint', 'ID3.joint', 'ID4.joint', 'ID5.joint', 'ID6.joint', 'ID1.gripper']

# 第 7 维：物体顶面高度（mm/100）。它让模型知道"这东西多高"，从而决定下探多少 ——
# 模型现在只会从 w（腕部图里的宽度像素）推远近，细物体（软管 12 mm）因此被读成"远"，
# 一路压到桌面（2026-11-23 实测：指尖 z 8–13 mm，示范 20–35 mm）。
# 训练用类别表，推理用 D435i 当场测量（见 data/object_heights.json）。
HEIGHTS_FILE = Path(__file__).resolve().parent.parent / 'data' / 'object_heights.json'


def load_heights():
    try:
        d = json.loads(HEIGHTS_FILE.read_text())
        return d.get('heights', {}), float(d.get('default_mm', 30))
    except (OSError, ValueError):
        return {}, 30.0


HEIGHTS, HEIGHT_DEFAULT = load_heights()
CAMERAS = ('cam_high', 'cam_left_wrist', 'cam_right_wrist')
# cam_high is the third-person slot: the D435i gives 848x480, the wrist camera 640x400.
# LeRobot needs ONE shape per key, so cam_high is written at 480x848 for every episode
# (the wrist image is resized up for episodes recorded without the external camera).
HIGH_HW = (480, 848)
TASK = 'grasp the object on the table'


def action_from(axes: dict) -> list[float]:
    """6 维关节目标（模型输出就是这 6 个）。"""
    return [float(axes[k]) / 1000.0 for k in ORDER]


STATE_DIM = 7          # 由 --state-dim 覆盖（main 里设置）


def state_from(axes: dict, obj_height_mm: float = None) -> list[float]:
    """6 维关节 + 第 7 维物体高度（mm/100）。"""
    if STATE_DIM <= 6:
        return action_from(axes)
    h = HEIGHT_DEFAULT if obj_height_mm is None else obj_height_mm
    return action_from(axes) + [float(h) / 100.0]


def stats(values: np.ndarray) -> dict:
    return {
        'min': values.min(0).tolist(),
        'max': values.max(0).tolist(),
        'mean': values.mean(0).tolist(),
        'std': values.std(0).tolist(),
        'count': [int(len(values))],
    }


def write_episode(out: Path, idx: int, offset: int, frames: list[Path], states: list[list[float]],
                  actions: list[list[float]], fps: int, prompt: str,
                  frames_high: list[Path] | None = None,
                  frames_depth: list[Path] | None = None) -> dict:
    chunk = idx // 1000
    data_dir = out / 'data' / f'chunk-{chunk:03d}'
    data_dir.mkdir(parents=True, exist_ok=True)
    n = len(frames)
    table = pa.table({
        'observation.state': pa.array(states, type=pa.list_(pa.float32(), len(states[0]))),
        'action': pa.array(actions, type=pa.list_(pa.float32(), len(ORDER))),
        'timestamp': pa.array([i / fps for i in range(n)], type=pa.float32()),
        'frame_index': pa.array(list(range(n)), type=pa.int64()),
        'episode_index': pa.array([idx] * n, type=pa.int64()),
        'index': pa.array(list(range(offset, offset + n)), type=pa.int64()),
        'task_index': pa.array([0] * n, type=pa.int64()),
    })
    pq.write_table(table, data_dir / f'episode_{idx:06d}.parquet')

    imgs = [np.asarray(imageio.imread(p)) for p in frames]
    hi = [np.asarray(imageio.imread(p)) for p in (frames_high or frames)]
    dep = [np.asarray(imageio.imread(p)) for p in frames_depth] if frames_depth else []

    def _fit(a, hw):
        if a.shape[:2] == hw:
            return a
        from PIL import Image as _Img          # cv2 clashes with numpy here
        return np.asarray(_Img.fromarray(a).resize((hw[1], hw[0]), _Img.BILINEAR))
    for cam in CAMERAS:
        vdir = out / 'videos' / f'chunk-{chunk:03d}' / f'observation.images.{cam}'
        vdir.mkdir(parents=True, exist_ok=True)
        if cam == 'cam_high':
            if frames_high:
                src = [_fit(a, HIGH_HW) for a in hi]
            else:
                # No external camera for this episode: write a BLACK slot instead of the
                # upscaled wrist image, so cam_high has ONE meaning (third-person view).
                # single_arm_policy then sets image_mask=False for a blank slot.
                src = [np.zeros((HIGH_HW[0], HIGH_HW[1], 3), np.uint8)] * len(imgs)
        elif cam == 'cam_right_wrist':
            # 有深度就用深度编码图占这个重复槽（模型没有槽位语义，见 pi0 embed_prefix）
            # 尺寸对齐腕部帧：info.json 里 cam_right_wrist 声明的是腕部尺寸，
            # 深度图是 848x480，直接写进去会让元数据与视频不一致
            if len(dep) == len(imgs):
                hw = (imgs[0].shape[0], imgs[0].shape[1])
                src = [_fit(a, hw) for a in dep]
            else:
                src = imgs
        else:
            src = imgs
        imageio.mimsave(vdir / f'episode_{idx:06d}.mp4', src, fps=fps, codec='libx264',
                        macro_block_size=8, quality=8)
    s = np.asarray(states, dtype=np.float32)
    a = np.asarray(actions, dtype=np.float32)
    return {
        'episode_index': idx, 'tasks': [prompt], 'length': n, 'episode_success': 'success',
        'stats': {'observation.state': stats(s), 'action': stats(a)},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', type=Path, required=True, help='episodes dir with index.csv')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--no-depth-slot', action='store_true',
                    help='有深度也不写进第 3 槽（统一写腕部图）。用于做"同数据、无深度"的对照')
    ap.add_argument('--state-dim', type=int, choices=(6, 7), default=7,
                    help='6 = 只关节（ours6 那一代），7 = 关节 + 物体高度（ours9 那一代）')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--prompt', default=None)
    ap.add_argument('--limit', type=int)
    ap.add_argument('--duplicate-ids', action='store_true',
                    help='--ids-file 里同一 id 出现几次就写几集（用于对难例过采样）')
    ap.add_argument('--ids-file', type=Path,
                    help='只导出这些 id（每行一个，来自 index.csv 的 id 列）')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--holdout', type=Path,
                    help='file with one episode id per line: those go to --holdout-out, not to --out')
    ap.add_argument('--holdout-out', type=Path, help='write the held-out episodes here (for eval_ours)')
    args = ap.parse_args()
    global STATE_DIM
    STATE_DIM = args.state_dim

    prompt = args.prompt or TASK
    rows = list(csv.DictReader(open(args.data / 'index.csv')))
    if args.limit:
        rows = rows[:args.limit]
    held = set()
    if args.holdout:
        held = {l.strip() for l in args.holdout.read_text().split() if l.strip()}
        if not args.holdout_out:
            raise SystemExit('--holdout needs --holdout-out')
        missing = held - {r['id'] for r in rows}
        if missing:
            raise SystemExit(f'holdout ids not in index.csv: {sorted(missing)[:5]}')
        print(f'holdout: {len(held)} episodes -> {args.holdout_out}')
    for path in (args.out, args.holdout_out):
        if path is not None and path.exists():
            if not args.overwrite:
                raise SystemExit(f'{path} exists; pass --overwrite')
            shutil.rmtree(path)
        if path is not None:
            path.mkdir(parents=True, exist_ok=True)

    missing_dirs = [r['id'] for r in rows if not (args.data / r['id']).is_dir()]
    if missing_dirs:
        print(f'!! 跳过 {len(missing_dirs)} 集（目录还没上传到服务器）：{missing_dirs[:3]}')
        rows = [r for r in rows if (args.data / r['id']).is_dir()]
    if getattr(args, 'ids_file', None):
        seq = [x.strip() for x in args.ids_file.read_text().split() if x.strip()]
        if getattr(args, 'duplicate_ids', False):
            # 保留重复：同一 id 出现几次就写几集（难例过采样用）
            by_id = {r['id']: r for r in rows}
            missing = [i for i in seq if i not in by_id]
            rows = [by_id[i] for i in seq if i in by_id]
            if missing:
                print(f'!! 缺 {len(missing)} 个 id（服务器上还没有）：{missing[:3]}')
            print(f'--ids-file(--duplicate-ids): 导出 {len(rows)} 集（含重复）')
        else:
            keep = set(seq)
            rows = [r for r in rows if r['id'] in keep]
            print(f'--ids-file: 只导出 {len(rows)} 集')
    train_rows = [r for r in rows if r['id'] not in held]
    out_dirs = [(args.out, train_rows, 'train')]
    if held:
        out_dirs.append((args.holdout_out, [r for r in rows if r['id'] in held], 'holdout'))
    for out, sel, tag in out_dirs:
        write_split(args, out, sel, tag, prompt)
    print(f'done: train {len(train_rows)}' + (f' / holdout {len(held)}' if held else ''))


def write_split(args, out, rows, tag, prompt):
    """Write one LeRobot dataset (train or holdout) for the given rows."""
    episodes, offset, depth_episodes = [], 0, 0
    for idx, r in enumerate(rows):
        ep = args.data / r['id']
        steps = [json.loads(l) for l in open(ep / 'steps.jsonl') if l.strip()]
        frames = [ep / 'frames' / s['frame'] for s in steps]
        # cam_high is the third-person slot in pi0.5/Aloha. Episodes recorded with
        # --save-ext have a D435i frame per step; those go there, the wrist stays in the
        # wrist slots. Episodes without it keep the old behaviour (wrist in all three).
        ext_key = 'frame_ext' if steps and steps[0].get('frame_ext') is not None else 'image_ext'
        frames_high = [ep / 'frames' / s[ext_key] for s in steps
                       if s.get(ext_key) and (ep / 'frames' / s[ext_key]).exists()]
        has_ext = len(frames_high) == len(steps)
        if not has_ext:
            frames_high = []          # no third-person view: cam_high will be written black
        # 深度槽（计划 B）：--save-ext 时每步还会存 NN_depth_rgb.png；整集齐全才用，
        # 否则退回腕部图（保持老数据集行为一致，不制造半黑半有）
        # 深度编码图可能是 PNG（本地原始）或 JPEG（窄带上传时的转码版）
        frames_depth = []
        for s in steps:
            stem = Path(s['frame']).stem
            for suf in ('_depth_rgb.png', '_depth_rgb.jpg'):
                f = ep / 'frames' / f'{stem}{suf}'
                if f.exists():
                    frames_depth.append(f)
                    break
            else:
                frames_depth.append(ep / 'frames' / f'{stem}_depth_rgb.png')   # 不存在，后面判空
        has_depth = all(f.exists() for f in frames_depth) and not args.no_depth_slot
        if not has_depth:
            frames_depth = []
        else:
            depth_episodes += 1
        obj_h = HEIGHTS.get(r.get('object') or '', HEIGHT_DEFAULT)
        if r.get('object') not in HEIGHTS:
            print(f'   !! {r["id"]} 物体 {r.get("object")} 不在高度表，用 {HEIGHT_DEFAULT} mm 兜底',
                  flush=True)
        states = [state_from(s['axes'], obj_h) for s in steps]
        actions = [action_from({k: s['axes'][k] + s['delta'][k] for k in s['axes']})
                   for s in steps]
        info = write_episode(out, idx, offset, frames, states, actions, args.fps, prompt,
                             frames_high=frames_high, frames_depth=frames_depth)
        offset += info['length']
        episodes.append(info)
    if depth_episodes:
        print(f'   {tag}: {depth_episodes} 集带深度（写进 cam_right_wrist 槽）', flush=True)
        if idx % 25 == 0:
            print(f'[{tag} {idx}/{len(rows)}] {r["id"]} frames {info["length"]}', flush=True)

    meta = out / 'meta'
    meta.mkdir(parents=True, exist_ok=True)
    with open(meta / 'episodes.jsonl', 'w') as fh:
        for e in episodes:
            row = {k: v for k, v in e.items() if k in ('episode_index', 'tasks', 'length', 'episode_success')}
            fh.write(json.dumps(row) + '\n')
    with open(meta / 'episodes_stats.jsonl', 'w') as fh:
        for e in episodes:
            fh.write(json.dumps({'episode_index': e['episode_index'], 'stats': e['stats']}) + '\n')
    with open(meta / 'tasks.jsonl', 'w') as fh:
        fh.write(json.dumps({'task_index': 0, 'task': prompt}) + '\n')

    info = {
        'codebase_version': 'v2.1',
        'robot_type': 'armpi_5dof',
        'total_episodes': len(episodes),
        'total_frames': offset,
        'total_tasks': 1,
        'chunks_size': 1000,
        'fps': args.fps,
        'splits': {'train': f'0:{len(episodes)}'},
        'data_path': 'data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet',
        'video_path': 'videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4',
        'features': {
            'action': {'dtype': 'float32', 'shape': [len(ORDER)], 'names': FEATURE_NAMES},
            'observation.state': {'dtype': 'float32', 'shape': [STATE_DIM],
                                  'names': FEATURE_NAMES + (['object.height_hm'] if STATE_DIM > 6 else [])},
            'observation.images.cam_high': {'dtype': 'video', 'shape': [HIGH_HW[0], HIGH_HW[1], 3],
                                            'names': ['height', 'width', 'channels']},
            'observation.images.cam_left_wrist': {'dtype': 'video', 'shape': [400, 640, 3],
                                                  'names': ['height', 'width', 'channels']},
            'observation.images.cam_right_wrist': {'dtype': 'video', 'shape': [400, 640, 3],
                                                   'names': ['height', 'width', 'channels']},
            'timestamp': {'dtype': 'float32', 'shape': [1], 'names': None},
            'frame_index': {'dtype': 'int64', 'shape': [1], 'names': None},
            'episode_index': {'dtype': 'int64', 'shape': [1], 'names': None},
            'index': {'dtype': 'int64', 'shape': [1], 'names': None},
            'task_index': {'dtype': 'int64', 'shape': [1], 'names': None},
        },
    }
    (meta / 'info.json').write_text(json.dumps(info, indent=2))
    print(f'done: {len(episodes)} episodes, {offset} frames -> {out}')


if __name__ == '__main__':
    main()
