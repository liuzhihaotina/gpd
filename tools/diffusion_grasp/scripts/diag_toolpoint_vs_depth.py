#!/usr/bin/env python3
"""Is the policy's planned close pose consistent with where the object really is?

NOTE 2026-12-04: the |planned - demonstrated| column is only meaningful inside the
(u, v) range the per-object fit was trained on.  At the frame edges the fit
extrapolates (e.g. v=466 vs a fit sampled up to v~350) and reports 100+ mm even on
successful grasps, so do not read that column as "the model is aiming 100 mm off".
The useful output of this script is the (u, v) of the object from depth only.

For every finished run:
  1.  object pixel from the D435i depth cloud only (no colour profile, no detector)
  2.  planned close tool point = forward kinematics of the pose at the close step
  3.  demonstrated tool point for that object pixel = close_toolpoint fit
  4.  |planned - demonstrated| tells whether the grasp was aimed at the object

If (4) is small on failures too, the perception/aim is fine and the failure is in
the approach/close execution; if it is large, the model is aiming at the wrong
place and a segmentation input could help.

    python3 scripts/diag_toolpoint_vs_depth.py            # all runs with result.json
    python3 scripts/diag_toolpoint_vs_depth.py --since 20261203
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import arm_kinematics as K                                # noqa: E402
import depth_encode as de                                 # noqa: E402
import run_v2 as R                                        # noqa: E402

AXES = '123456'


def cluster(depth, Kmtx, h_expect=None, h_tol=14.0, amin=800, amax=12000,
            max_foot=70, max_len=140, zmax=0.9):
    """Nearest table object in the cloud; geometry only."""
    plane = de.fit_plane_ransac(depth, Kmtx)
    if plane is None:
        return None
    P = de.backproject(depth, Kmtx)
    hmm = (P @ plane[0] + plane[1]) * 1000.0
    h, w = depth.shape
    m = (hmm > 6) & (hmm < 200) & (depth > 0) & (depth < zmax)
    m[: int(0.35 * h)] = False
    m[:, : int(0.06 * w)] = False
    yy, xx = np.nonzero(m)
    if len(xx) < 400:
        return None
    pts = P[yy, xx]
    vox = {}
    for i, k in enumerate(map(tuple, np.floor(pts / 0.015).astype(int))):
        vox.setdefault(k, []).append(i)
    seen, comps = set(), []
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
        comps.append(comp)
    best = None
    for comp in comps:
        if not (amin <= len(comp) <= amax):
            continue
        sub = np.array(comp)
        q = pts[sub]
        fx, fy = np.ptp(q[:, 0]) * 1000, np.ptp(q[:, 1]) * 1000
        if fx > max_foot or fy > max_len:
            continue
        hmed = float(np.median(hmm[yy[sub], xx[sub]]))
        # 只接受高度接近被评估物体的簇：底座 100+ mm、充电线 20 mm 都会被滤掉
        if h_expect is not None and abs(hmed - h_expect) > h_tol:
            continue
        z = float(q[:, 2].mean())
        if best is None or z < best[0]:
            best = (z, float(xx[sub].mean()), float(yy[sub].mean()),
                    float(np.median(hmm[yy[sub], xx[sub]])))
    return best


def close_pose(run: pathlib.Path):
    steps = [json.loads(l) for l in (run / 'steps.jsonl').open() if l.strip()]
    for s in reversed(steps):
        if s.get('close'):
            return {k: float(s['axes_before'][k]) for k in AXES}
    if steps:
        return {k: float(steps[-1]['axes_before'][k]) for k in AXES}
    return None


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default='20261201')
    ap.add_argument('--pattern', default='v2_*')
    args = ap.parse_args()

    rows = []
    for run in sorted((ROOT / 'data/real_runs').glob(args.pattern)):
        if run.name[3:11] < args.since:
            continue
        res_p = run / 'result.json'
        if not res_p.exists():
            continue
        res = json.loads(res_p.read_text())
        if res.get('success') is None or not res.get('object'):
            continue
        obj = res['object']
        depths = sorted((run / 'frames').glob('*_depth.npz'))
        if not depths:
            continue
        # 物体静止：取开头几帧里最可靠的一次（臂还没挡住）
        got = None
        for f in depths[:5]:
            z = np.load(f)
            got = cluster(z['depth'], z['K'], h_expect=res.get('object_height_mm'))
            if got:
                break
        pose = close_pose(run)
        if not got or pose is None:
            continue
        z_m, u, v, hmm = got
        tp = R.close_toolpoint(obj, u, v)                    # (x, z) mm 示范给了这个像素
        fk = K.fk(pose)
        if tp is None:
            continue
        dx = fk[0] * 1000 - tp[0]
        dz = fk[2] * 1000 - tp[1]
        rows.append(dict(run=run.name, obj=obj, ok=res['success'],
                         u=round(u), v=round(v), h=round(hmm, 1),
                         dx=round(dx, 1), dz=round(dz, 1),
                         d=round(float(np.hypot(dx, dz)), 1),
                         id1=res.get('id1_after_close')))

    if not rows:
        print('没有可用数据')
        return
    print(f"{'run':<22}{'obj':<20}{'ok':<6}{'u':>4}{'v':>4}{'h':>6}{'dx':>7}{'dz':>7}{'|d|':>7}{'ID1':>6}")
    for r in rows:
        print(f"{r['run']:<22}{r['obj']:<20}{str(r['ok']):<6}{r['u']:>4}{r['v']:>4}"
              f"{r['h']:>6.0f}{r['dx']:>7.1f}{r['dz']:>7.1f}{r['d']:>7.1f}{str(r['id1']):>6}")
    for tag in (True, False):
        g = [r for r in rows if r['ok'] is tag]
        if g:
            d = np.array([r['d'] for r in g])
            print(f"{'成功' if tag else '失败'} n={len(g)}  |d| 中位 {np.median(d):.1f} mm  "
                  f"p90 {np.percentile(d, 90):.1f}  最大 {d.max():.1f}")


if __name__ == '__main__':
    main()
