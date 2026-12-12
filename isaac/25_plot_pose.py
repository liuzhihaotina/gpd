#!/usr/bin/env python3
"""本地：把云仿真 dump 的 body 位姿画成骨架动图（PIL，无 matplotlib 依赖）。

用法：python3 isaac/25_plot_pose.py [--npz isaac/assets/pose_iter900.npz]
输出：docs/assets/reach_pose.gif + reach_pose_frame.png
"""
import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

SIM = Path(__file__).resolve().parent.parent
EDGES = [
    ("base_link", "link1"), ("link1", "link2"), ("link2", "link3"),
    ("link3", "link4"), ("link4", "link5"), ("link5", "gripper_link"),
    ("gripper_link", "l_link"), ("gripper_link", "r_link"),
    ("l_link", "l_in_link"), ("l_in_link", "l_out_link"),
    ("r_link", "r_in_link"), ("r_in_link", "r_out_link"),
    ("link4", "camera_connet_link"),
]


def project(p, az=-55.0, el=18.0):
    a, e = math.radians(az), math.radians(el)
    x, y, z = p[..., 0], p[..., 1], p[..., 2]
    xr = x * math.cos(a) - y * math.sin(a)
    yr = x * math.sin(a) + y * math.cos(a)
    u = xr
    v = yr * math.sin(e) + z * math.cos(e)
    return u, v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", default=str(SIM / "isaac/assets/pose_iter900.npz"))
    args = ap.parse_args()
    d = np.load(args.npz, allow_pickle=True)
    bodies, targets, names = d["bodies"], d["targets"], list(d["body_names"])
    idx = {n: i for i, n in enumerate(names)}
    W, H, S = 640, 480, 900.0
    cx, cy = W / 2, H * 0.62

    frames = []
    for t in range(0, len(bodies), 2):
        img = Image.new("RGB", (W, H), (245, 245, 248))
        dr = ImageDraw.Draw(img)
        u, v = project(bodies[t])
        pts = [(cx + ui * S, cy - vi * S) for ui, vi in zip(u, v)]
        # 地面网格
        for g in np.arange(-0.4, 0.81, 0.2):
            for axis in (0, 1):
                p0 = np.array([g, -0.4, 0.0]) if axis == 0 else np.array([-0.4, g, 0.0])
                p1 = np.array([g, 0.8, 0.0]) if axis == 0 else np.array([0.8, g, 0.0])
                a0, a1 = project(p0), project(p1)
                dr.line([(cx + a0[0] * S, cy - a0[1] * S), (cx + a1[0] * S, cy - a1[1] * S)],
                        fill=(210, 210, 215), width=1)
        for a, b in EDGES:
            if a in idx and b in idx:
                dr.line([pts[idx[a]], pts[idx[b]]], fill=(30, 90, 200), width=4)
        for n, i in idx.items():
            r = 5 if n in ("base_link", "gripper_link") else 3
            dr.ellipse([pts[i][0] - r, pts[i][1] - r, pts[i][0] + r, pts[i][1] + r],
                       fill=(20, 60, 160))
        tu, tv = project(targets[t])
        tx, ty = cx + tu * S, cy - tv * S
        dr.line([(tx - 8, ty), (tx + 8, ty)], fill=(220, 40, 40), width=3)
        dr.line([(tx, ty - 8), (tx, ty + 8)], fill=(220, 40, 40), width=3)
        ee = pts[idx["gripper_link"]]
        dr.ellipse([ee[0] - 4, ee[1] - 4, ee[0] + 4, ee[1] + 4], outline=(0, 160, 60), width=2)
        dr.text((10, 10), f"Reach iter900  t={t/30:.2f}s  blue=arm  red=target  green=EE",
                fill=(60, 60, 60))
        frames.append(img)
    out = SIM / "docs/assets"
    out.mkdir(parents=True, exist_ok=True)
    frames[0].save(out / "reach_pose.gif", save_all=True, append_images=frames[1:],
                   duration=67, loop=0)
    frames[len(frames) // 2].save(out / "reach_pose_frame.png")
    print("SAVED:", out / "reach_pose.gif", f"{len(frames)} frames")


if __name__ == "__main__":
    main()
