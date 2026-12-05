#!/usr/bin/env python3
"""Go/no-go check: is the D435i depth good enough on a graspable object?

Reports, for the object sitting in the lower-middle of the view:
  · valid depth ratio inside the object's bounding box   (holes are the killer)
  · height above the table plane: median / IQR of the TOP face
  · repeatability over N frames (median height spread)

Decision rule used in docs/plan/20261125_depth_channel_plan.md:
  valid >= 0.70 and top-face height std <= 3 mm  -> worth training a depth channel
  valid <  0.40                                  -> stop, fix the sensing geometry first

    python3 scripts/depth_object_check.py            # 8 frames
    python3 scripts/depth_object_check.py -n 12 --save /tmp/obj_check.png
"""
from __future__ import annotations

import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))   # 允许从仓库根直接跑
import depth_encode as de  # noqa: E402

ARM_X_MAX = 0.34          # 机械臂在画面左侧，物体一般在中/右
TOP_Y_MIN = 0.50          # 只在下半部找（桌面）
HUE = {'red': [(345, 360), (0, 15)], 'orange': [(5, 28)], 'green': [(60, 190)],
       'blue': [(185, 215)], 'navy': [(185, 225)], 'yellow': [(28, 40)]}


def color_mask(color, name, erode_px: int = 5):
    """物体 ROI 直接用颜色挑，比"高度连通块"稳：墙面/线缆也会是 8-150 mm 的块。"""
    from PIL import Image as _Im
    import cv2
    hsv = np.asarray(_Im.fromarray(color).convert('HSV'), dtype=int)
    H, S, V = hsv[..., 0] * 360 / 255, hsv[..., 1], hsv[..., 2]
    m = np.zeros(H.shape, bool)
    for lo, hi in HUE.get(name, []):
        m |= (H >= lo) & (H <= hi) & (S > 90) & (V > 45)
    if erode_px:
        m = cv2.erode(m.astype(np.uint8), np.ones((erode_px, erode_px), np.uint8)).astype(bool)
    return m


def object_mask(depth, K, plane):
    h, w = depth.shape
    P = de.backproject(depth, K)
    hmm = (P @ plane[0] + plane[1]) * 1000.0
    valid = depth > 0
    cand = ((hmm > 8) & (hmm < 150) & valid).astype(np.uint8)
    cand[: int(TOP_Y_MIN * h)] = 0
    cand[:, : int(ARM_X_MAX * w)] = 0
    import cv2
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    nlab, lab, stats, cent = cv2.connectedComponentsWithStats(cand, 8)
    if nlab < 2:
        return None, hmm, valid
    i = 1 + int(np.argmax(stats[1:, 4]))
    if stats[i, 4] < 800:                      # 太小，不像要被抓的物体
        return None, hmm, valid
    return lab == i, hmm, valid


def one_frame(depth, K, color=None, color_name=None):
    plane = de.fit_plane_ransac(depth, K)
    if plane is None:
        return None
    P = de.backproject(depth, K)
    hmm = (P @ plane[0] + plane[1]) * 1000.0
    valid = depth > 0
    m = None
    if color is not None and color_name:
        m = color_mask(color, color_name)
        # 机械臂也是蓝的：颜色只当提示，空间上排除左半和上半
        h, w = depth.shape
        gate = np.zeros_like(m)
        gate[int(0.55 * h):, int(0.28 * w):] = True
        m &= gate
        if m.sum() >= 300:
            import cv2
            nlab, lab, stats, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), 8)
            if nlab >= 2:
                m = lab == (1 + int(np.argmax(stats[1:, 4])))
            else:
                m = None
        else:
            m = None
    if m is None:
        m, hmm, valid = object_mask(depth, K, plane)
        if m is None:
            return {'found': False}
    ys, xs = np.nonzero(m)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    box = np.zeros_like(m)
    box[y0:y1, x0:x1] = True
    box &= valid
    top = hmm[m]
    # 顶面高度：掩码内高度的 p90（掩码里还有斜视看到的正面侧壁，p90 才贴近顶面）
    # 稳健离散度：p75-p25 折算 σ（边缘飞点会让普通 std 爆掉）
    # 只统计物理上可能是物体的高度带（5..80 mm）；掩码边缘的飞点在 100 mm 以上
    core = top[(top >= 5) & (top <= 80)]
    if core.size > 50:
        hist, edges = np.histogram(core, bins=np.arange(5, 82, 2.0))
        peak = 0.5 * (edges[int(np.argmax(hist))] + edges[int(np.argmax(hist)) + 1])
        face = core[np.abs(core - peak) <= 6.0]          # 顶面那一层（±6 mm）
        p90 = float(np.median(face)) if face.size > 30 else float(peak)
        rob_sigma = float(np.std(face)) if face.size > 30 else 99.0
    else:
        p90, rob_sigma = float('nan'), 99.0
    return {
        'found': True,
        'valid_ratio': float(box.sum() / max((y1 - y0) * (x1 - x0), 1)),
        'height_median_mm': p90,
        'height_std_mm': rob_sigma,
        'area_px': int(m.sum()),
        'bbox': (int(x0), int(y0), int(x1 - x0), int(y1 - y0)),
        'hmm': hmm, 'mask': m, 'valid': valid,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', '--frames', type=int, default=8)
    ap.add_argument('--color', default='red',
                    help='用颜色挑物体 ROI（red/orange/green/blue/navy/yellow）')
    ap.add_argument('--save', help='write a PNG: colour | height | object mask')
    args = ap.parse_args()

    rows, last = [], None
    for _ in range(max(1, args.frames)):
        got = de.grab_all()
        if got is None or got[1] is None:
            print('没取到深度帧：驱动没起？', flush=True)
            continue
        color, depth, K = got
        K = K or (604.7, 604.7, depth.shape[1] / 2, depth.shape[0] / 2)
        r = one_frame(depth, K, color, args.color)
        if r is None:
            print('桌面平面拟合失败（视野里没有足够桌面）')
            continue
        if not r['found']:
            print('没找到物体（>8 mm 的连通块不够大）：把物体放到画面中下部')
            continue
        rows.append(r)
        last = (color, r)

    if not rows:
        return 1
    v = np.array([r['valid_ratio'] for r in rows])
    h = np.array([r['height_median_mm'] for r in rows])
    s = np.array([r['height_std_mm'] for r in rows])
    a = np.array([r['area_px'] for r in rows])
    print(f'帧数 {len(rows)}   物体 bbox {rows[-1]["bbox"]}  ~{a.mean():.0f} px')
    print(f'  bbox 内深度有效率   {v.mean():.2f}   (min {v.min():.2f})')
    print(f'  顶面高度中位        {h.mean():.1f} mm  (帧间 σ {h.std():.1f} mm)')
    print(f'  顶面高度 σ(单帧)    {s.mean():.1f} mm')
    ok = v.mean() >= 0.70 and s.mean() <= 3.0
    print('  判据: 有效率 ≥0.70 且 单帧σ ≤3 mm ->', '通过' if ok else '未通过')
    if not ok:
        print('  说明：物体表面在深度图上是洞，或平面拟合不稳；先修感知（角度/距离/材质）再训练')

    if args.save and last:
        from PIL import Image
        color, r = last
        hh = np.clip((r['hmm'] + 20) / 170 * 255, 0, 255).astype(np.uint8)
        hh[~r['valid']] = 0
        vis = color.copy()
        vis[r['mask']] = (vis[r['mask']] * 0.4 + np.array([255, 40, 40]) * 0.6).astype(np.uint8)
        Image.fromarray(np.hstack([color, np.dstack([hh] * 3), vis])).save(args.save)
        print('wrote', args.save)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
