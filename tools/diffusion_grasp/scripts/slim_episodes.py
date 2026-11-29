#!/usr/bin/env python3
"""把 episode 瘦身后打包，用于窄带上传（本机→云只有 30-100 KB/s）。

    python3 scripts/slim_episodes.py --ids /tmp/new_ids.txt --out /tmp/slim.tgz

做了什么：
  · 腕部帧原样复制（训练主视角，不动）
  · 外视角缩到 448 宽 JPEG q92（训练时会缩到 224，细节够用）
  · 深度编码图缩到 424 宽 JPEG q85（原始 PNG 太大，且同样会被缩到 224）
  · 丢原始 *_depth.npz（训练不用它；换编码参数时再回本地重算）
  · 带上 steps.jsonl / detections.jsonl / label.json / meta.json

实测：66 集 475 MB → 100 MB。上传用 split 成 8 MB 分片 + 逐片 md5 校验。
"""
from __future__ import annotations

import argparse
import pathlib
import tarfile

from PIL import Image

KEEP_EXTRA = ('steps.jsonl', 'detections.jsonl', 'label.json', 'meta.json')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=pathlib.Path, default=pathlib.Path('data/episodes'))
    ap.add_argument('--ids', type=pathlib.Path, required=True, help='每行一个 episode id')
    ap.add_argument('--out', type=pathlib.Path, required=True)
    ap.add_argument('--ext-width', type=int, default=448)
    ap.add_argument('--depth-width', type=int, default=424)
    args = ap.parse_args()

    ids = [x.strip() for x in args.ids.read_text().split() if x.strip()]
    kept = {'jpg': 0, 'ext': 0, 'djpg': 0}
    with tarfile.open(args.out, 'w:gz') as tar:
        for i in ids:
            src = args.episodes / i
            if not src.is_dir():
                print(f'  !! 跳过（不存在）{i}')
                continue
            for f in sorted(src.iterdir()):
                if f.name in KEEP_EXTRA:
                    tar.add(f, arcname=f'{i}/{f.name}')
            frames = src / 'frames'
            if not frames.is_dir():
                continue
            for f in sorted(frames.iterdir()):
                n = f.name
                if n.endswith('_depth.npz'):
                    continue
                dst_name = f'{i}/frames/{n}'
                if n.endswith('_depth_rgb.png') or n.endswith('_depth_rgb.jpg'):
                    im = Image.open(f).convert('RGB')
                    w = args.depth_width
                    h = round(im.height * w / im.width)
                    tmp = pathlib.Path('/tmp/_slim_depth.jpg')
                    im.resize((w, h), Image.BILINEAR).save(tmp, quality=85)
                    tar.add(tmp, arcname=f'{i}/frames/{n.rsplit("_depth_rgb", 1)[0]}_depth_rgb.jpg')
                    kept['djpg'] += tmp.stat().st_size
                elif n.endswith('_ext.jpg'):
                    im = Image.open(f).convert('RGB')
                    w = args.ext_width
                    h = round(im.height * w / im.width)
                    tmp = pathlib.Path('/tmp/_slim_ext.jpg')
                    im.resize((w, h), Image.BILINEAR).save(tmp, quality=92)
                    tar.add(tmp, arcname=dst_name)
                    kept['ext'] += tmp.stat().st_size
                else:
                    tar.add(f, arcname=dst_name)
                    kept['jpg'] += f.stat().st_size
    print(f'{len(ids)} 集 → {args.out}  {args.out.stat().st_size / 1e6:.1f} MB')
    print({k: round(v / 1e6, 1) for k, v in kept.items()})


if __name__ == '__main__':
    main()
