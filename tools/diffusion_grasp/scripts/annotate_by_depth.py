#!/usr/bin/env python3
"""Annotate u/v from the depth map when the colour profile cannot see the object.

    python3 scripts/annotate_by_depth.py --object lip_balm_18mm            # report
    python3 scripts/annotate_by_depth.py --object lip_balm_18mm --apply    # write

Why: the lip balm is a white tube on a white table, so the colour blob detector
finds nothing and all 42 episodes ended up with u/v = null.  The D435i depth
frame does see it (18 mm above a flat table), and `depth_object_check.one_frame`
already contains the segmentation with the arm gated out (left 34 %, top 50 %).

Rows are appended with `"source": "backfill_depth"` and never overwrite an
existing u/v, exactly like backfill_uv.py.
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import cv2                                           # noqa: E402
import numpy as np                                   # noqa: E402
import depth_encode as de                            # noqa: E402


def segment(depth, K, amin=800, amax=9000, zmax=0.9):
    """3-D euclidean clustering; the object is the near cluster on the table.

    Plain 2-D height blobs merge the object with the white charger/cable that
    hangs on the wall behind it (they overlap in the image but are ~18 cm apart
    in depth), and a standing lip balm is 100 mm tall so the 2-D height window
    rejects it.  Clustering in the point cloud fixes both.
    """
    plane = de.fit_plane_ransac(depth, K)
    if plane is None:
        return None
    P = de.backproject(depth, K)
    hmm = (P @ plane[0] + plane[1]) * 1000.0
    h, w = depth.shape
    m = (hmm > 6) & (hmm < 200) & (depth > 0) & (depth < zmax)
    m[: int(0.35 * h)] = False          # 机械臂在上方
    # 左侧只切掉 6%：物体可能就摆在机械臂底座旁边（唇膏 20261202_064133 在 u=154），
    # 靠下面的 3D 尺寸过滤把底座排除，而不是靠位置门限
    m[:, : int(0.06 * w)] = False
    yy, xx = np.nonzero(m)
    if len(xx) < 400:
        return None
    pts = P[yy, xx]
    vox = {}
    for i, k in enumerate(map(tuple, np.floor(pts / 0.015).astype(int))):
        vox.setdefault(k, []).append(i)
    seen, clusters = set(), []
    for k in vox:
        if k in seen:
            continue
        q = [k]; seen.add(k); comp = []
        while q:
            c = q.pop(); comp.extend(vox[c])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        nk = (c[0] + dx, c[1] + dy, c[2] + dz)
                        if nk in vox and nk not in seen:
                            seen.add(nk); q.append(nk)
        clusters.append(comp)
    def extent(c):
        q = pts[np.array(c)]
        return (float(np.ptp(q[:, 0]) * 1000), float(np.ptp(q[:, 1]) * 1000),
                float(np.ptp(q[:, 2]) * 1000))

    good = []
    for c in clusters:
        if not (amin <= len(c) <= amax):
            continue
        ex, ey, ez = extent(c)
        # 指尖大小：18 mm 唇膏 3D 尺寸约 19-21 × 62-64 × 22-28 mm；
        # 机械臂底座要宽得多，靠这一条排除
        if ex > 45 or ey > 130:
            continue
        good.append(c)
    if not good:
        return None
    # 最近的簇（相机 z 最小）= 桌上待抓的物体；墙上的线缆在 z≈0.5 m
    c = min(good, key=lambda c: float(np.mean(pts[c, 2])))
    sub = np.array(c)
    ys, xs = yy[sub], xx[sub]
    return {'found': True, 'u': float(xs.mean()), 'v': float(ys.mean()),
            'w': int(np.ptp(xs)), 'h': int(np.ptp(ys)),
            'height_mm': round(float(np.median(hmm[ys, xs])), 1),
            'z_m': round(float(np.mean(pts[sub, 2])), 2),
            'area_px': int(len(sub)), 'mask': None}


def depths(ep: pathlib.Path, all_frames: bool = False):
    out = []
    files = sorted((ep / 'frames').glob('*_depth.npz'))
    # 物体是静态的，机械臂会盖住它：默认只看开头未遮挡的那几帧；
    # 有些集前几帧物体还没进视野（2026-12-03），失败时扫全片
    if not all_frames:
        files = files[:6]
    for f in files:
        z = np.load(f)
        out.append((z['depth'], z['K']))
    return out


def has_uv(ep: pathlib.Path) -> bool:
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


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--object', required=True)
    ap.add_argument('--apply', action='store_true')
    ap.add_argument('--scan-all', action='store_true',
                    help='失败时扫全片（物体可能前几帧还不在视野里）')
    args = ap.parse_args()

    rows = [r for r in csv.DictReader(open(ROOT / 'data/episodes/index.csv'))
            if r['object'] == args.object]
    print(f'{args.object}: {len(rows)} 集')
    todo, ok, fail = [], 0, []
    for r in rows:
        ep = ROOT / 'data/episodes' / r['id']
        if has_uv(ep):
            ok += 1
            continue
        got = depths(ep)
        if not got:
            fail.append((r['id'], 'no depth'))
            continue
        # 多帧投票：物体不动、机械臂会动；单帧很容易挑到桌上那根白色充电线
        votes = []
        for depth, K in got:
            res = segment(depth, K)
            if res and res.get('found'):
                votes.append(res)
        if not votes:
            fail.append((r['id'], 'no blob in 8 frames'))
            continue
        best, n = None, 0
        for v in votes:
            near = [x for x in votes if abs(x['u'] - v['u']) < 25 and abs(x['v'] - v['v']) < 25]
            if len(near) > n:
                n, best = len(near), v
        if n < 1 and args.scan_all:
            votes = []
            for depth, K in depths(ep, all_frames=True):
                res = segment(depth, K)
                if res and res.get('found'):
                    votes.append(res)
            for v in votes:
                near = [x for x in votes if abs(x['u'] - v['u']) < 25 and abs(x['v'] - v['v']) < 25]
                if len(near) > n:
                    n, best = len(near), v
        if n < 1:
            fail.append((r['id'], 'no vote'))
            continue
        best = dict(best); best['votes'] = n
        todo.append((ep, best))

    print(f'已有 u/v {ok} 集；可回填 {len(todo)} 集；失败 {len(fail)} 集')
    ws = [t[1].get('w') for t in todo if t[1].get('w')]
    if ws:
        print(f'实测宽度 w：中位 {np.median(ws):.0f} px  范围 {min(ws)}-{max(ws)}')
    for ep, res in todo[:5]:
        print(f'   {ep.name}  u{res["u"]:.0f} v{res["v"]:.0f} w{res.get("w")} '
              f'{res.get("height_mm")} mm z{res.get("z_m")}m  {res.get("votes")} 票')
    if not args.apply:
        print('（只报告，加 --apply 写入）')
        return

    for ep, res in todo:
        row = {'frame': '000',
               'features': {'u': float(res['u']), 'v': float(res['v']),
                            'w': int(res.get('w') or 0), 'h': int(res.get('h') or 0),
                            'height_mm': res.get('height_mm'), 'z_m': res.get('z_m')},
               'source': 'backfill_depth'}
        with (ep / 'detections.jsonl').open('a') as fh:
            fh.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(f'已写入 {len(todo)} 集')
    for e, why in fail[:5]:
        print('  失败', e, why)


if __name__ == '__main__':
    main()
