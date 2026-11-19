#!/usr/bin/env python3
"""Fill in missing u/v by re-running the colour blob detector on the stored frames.

    python3 scripts/backfill_uv.py                    # report only
    python3 scripts/backfill_uv.py --apply            # write into detections.jsonl
    python3 scripts/backfill_uv.py --object red_block_30mm --apply

Why: the per-object close-pose fit and the nearest-neighbour hints need u/v, and only 222
of 514 collected episodes have it. The ones collected before 2026-11-15 used guessed colour
ranges (the green block matched zero pixels until the range was measured), so their
detections.jsonl holds u=None even though the frames are fine.

Backfilled rows are marked `"source": "backfill"` and appended to the episode's
detections.jsonl, never overwriting an existing u/v.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import run_v2 as R                                        # noqa: E402 - reuse SERVO_COLORS/object_stats
from PIL import Image                                     # noqa: E402


def profile_color(obj: str) -> tuple[str, str | None, int]:
    p = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(obj) or {}
    return p.get('color', 'orange'), p.get('hsv'), int(p.get('min_area', 300))


def has_uv(ep: Path) -> bool:
    det = ep / 'detections.jsonl'
    if not det.exists():
        return False
    for line in det.open():
        try:
            f = json.loads(line).get('features') or {}
        except json.JSONDecodeError:
            continue
        if f.get('u') is not None:
            return True
    return False


def first_frame(ep: Path) -> Path | None:
    for pat in ('*.jpg', '*.png'):
        frames = sorted((ep / 'frames').glob(pat))
        if frames:
            return frames[0]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--object')
    ap.add_argument('--apply', action='store_true')
    args = ap.parse_args()

    todo, done, failed = [], 0, []
    eps = sorted((ROOT / 'data/collect').glob('*/*/*')) + sorted((ROOT / 'data/episodes').glob('*'))
    for ep in eps:
        meta = ep / 'meta.json'
        if not meta.exists() or not (ep / 'steps.jsonl').exists():
            continue
        m = json.loads(meta.read_text())
        obj = m.get('object') or (m.get('index') or {}).get('object')
        if args.object and obj != args.object:
            continue
        if has_uv(ep):
            done += 1
            continue
        fr = first_frame(ep)
        if fr is None:
            failed.append((ep, 'no frames'))
            continue
        color, hsv, area = profile_color(obj)
        try:
            st = R.object_stats(Image.open(fr).convert('RGB'), color, hsv, area)
        except Exception as exc:                           # noqa: BLE001
            failed.append((ep, f'{type(exc).__name__}'))
            continue
        if not st:
            failed.append((ep, f'no blob ({color})'))
            continue
        todo.append((ep, obj, st))

    print(f'已有 u/v {done} 集；可回填 {len(todo)} 集；仍失败 {len(failed)} 集')
    by_obj: dict[str, int] = {}
    for _, obj, _ in todo:
        by_obj[obj] = by_obj.get(obj, 0) + 1
    for obj, n in sorted(by_obj.items(), key=lambda kv: -kv[1]):
        print(f'   {str(obj):26s} +{n}')
    if not args.apply:
        for ep, obj, st in todo[:5]:
            print(f'   {ep.parent.parent.name}/{ep.name} {obj} → u{st[0]:.0f} v{st[1]:.0f} w{st[2]}')
        print('（只报告，加 --apply 写入）')
        return

    for ep, obj, st in todo:
        det = ep / 'detections.jsonl'
        u, v, w, h = st
        row = {'frame': '000', 'features': {'u': u, 'v': v, 'w': w, 'h': h},
               'source': 'backfill'}
        with det.open('a') as fh:
            fh.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(f'已写入 {len(todo)} 集')
    if failed:
        print(f'失败 {len(failed)}（前 5 个）：')
        for ep, why in failed[:5]:
            print(f'   {ep.name} {why}')


if __name__ == '__main__':
    main()
