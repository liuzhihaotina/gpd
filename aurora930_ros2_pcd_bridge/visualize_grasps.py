#!/usr/bin/env python3
"""Render GPD grasps onto the point cloud as PNG images (no OpenGL needed).

Why this exists: PCL's built-in VTK viewer segfaults on some Mesa/Intel
setups, so instead of an interactive window we draw the scene offline with
matplotlib's Agg backend (pure CPU, no display/GL required).

Pipeline:
  1. load XYZ points from the binary PCD
  2. crop to the GPD workspace box (so the object, not the whole room, is shown)
  3. read the grasp poses exported by detect_grasps (GPD_GRASP_CSV)
  4. draw the point cloud + the best grasp's gripper from 3 view angles -> PNG

Usage:
  python3 visualize_grasps.py <cloud.pcd> <grasps.csv> <out.png> [num_grasps]
"""
import sys
import numpy as np
import matplotlib

matplotlib.use("Agg")  # offline rendering, no display / OpenGL
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (registers 3d projection)

# ---- GPD workspace box (keep in sync with cfg/aurora930_params.cfg) ----
WORKSPACE = (-0.109, 0.024, -0.126, -0.005, 0.128, 0.255)

# Gripper geometry from cfg/hand_geometry.cfg (metres).
HAND_DEPTH = 0.06
HAND_OUTER_DIAMETER = 0.12
FINGER_WIDTH = 0.01


def load_xyz(path):
    with open(path, "rb") as f:
        npts = 0
        while True:
            line = f.readline()
            if line.startswith(b"POINTS"):
                npts = int(line.split()[1])
            if line.startswith(b"DATA"):
                break
        raw = f.read()
    if npts == 0:
        return np.empty((0, 3))
    # Derive the byte stride from the payload: PointXYZ may be 12 bytes (x,y,z)
    # or 16 bytes (x,y,z + pad) depending on PCL version. First 12 are XYZ.
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected PCD stride {stride} (<12) for {npts} pts")
    buf = np.frombuffer(raw[: npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    good = np.isfinite(xyz).all(axis=1)
    return xyz[good]


def crop_workspace(xyz, box, pad=0.05):
    xmin, xmax, ymin, ymax, zmin, zmax = box
    m = (
        (xyz[:, 0] >= xmin - pad) & (xyz[:, 0] <= xmax + pad)
        & (xyz[:, 1] >= ymin - pad) & (xyz[:, 1] <= ymax + pad)
        & (xyz[:, 2] >= zmin - pad) & (xyz[:, 2] <= zmax + pad)
    )
    return xyz[m]


def draw_gripper(ax, pos, approach, binormal, axis, width):
    """Draw a simple 2-finger gripper as line segments."""
    hw = 0.5 * HAND_OUTER_DIAMETER
    # finger base line (perpendicular to approach, along binormal)
    left = pos - hw * binormal
    right = pos + hw * binormal
    # fingertips extend forward along approach
    left_tip = left + HAND_DEPTH * approach
    right_tip = right + HAND_DEPTH * approach
    segs = [
        (left, right),          # back plate
        (left, left_tip),       # left finger
        (right, right_tip),     # right finger
    ]
    for a, b in segs:
        ax.plot(
            [a[0], b[0]], [a[1], b[1]], [a[2], b[2]],
            color="red", linewidth=2.5,
        )
    # approach arrow (green) from behind the grasp toward the object
    back = pos - 0.04 * approach
    ax.plot(
        [back[0], pos[0]], [back[1], pos[1]], [back[2], pos[2]],
        color="green", linewidth=2.0,
    )


def main():
    pcd_path = sys.argv[1]
    csv_path = sys.argv[2]
    out_path = sys.argv[3]
    num_grasps = int(sys.argv[4]) if len(sys.argv) > 4 else 1

    xyz = load_xyz(pcd_path)
    obj = crop_workspace(xyz, WORKSPACE)
    if len(obj) == 0:
        obj = xyz
    print(f"loaded {len(xyz)} pts, {len(obj)} in workspace")

    grasps = np.genfromtxt(csv_path, delimiter=",", names=True)
    grasps = np.atleast_1d(grasps)
    
    if len(grasps) == 0:
        print("警告: GPD 未生成任何抓取，跳过可视化")
        # 创建空白图保存，避免流程中断
        fig = plt.figure(figsize=(6, 4))
        ax = fig.add_subplot(111)
        ax.text(0.5, 0.5, "No grasps generated", ha='center', va='center', fontsize=16)
        ax.axis('off')
        fig.savefig(out_path, dpi=120)
        print(f"saved placeholder {out_path}")
        return

    views = [(20, -60), (90, -90), (0, 0)]  # (elev, azim): oblique, top, front
    titles = ["oblique", "top", "front"]
    fig = plt.figure(figsize=(18, 6))

    for i, ((elev, azim), title) in enumerate(zip(views, titles)):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        ax.scatter(
            obj[:, 0], obj[:, 1], obj[:, 2],
            s=2, c=obj[:, 2], cmap="viridis", alpha=0.5,
        )
        for g in grasps[:num_grasps]:
            pos = np.array([g["px"], g["py"], g["pz"]])
            approach = np.array([g["approach_x"], g["approach_y"], g["approach_z"]])
            binormal = np.array([g["binormal_x"], g["binormal_y"], g["binormal_z"]])
            axis = np.array([g["axis_x"], g["axis_y"], g["axis_z"]])
            draw_gripper(ax, pos, approach, binormal, axis, g["grasp_width"])
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(f"{title}  (best score={grasps[0]['score']:.1f})")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        # equal aspect
        c = obj.mean(axis=0)
        r = max(obj.max(axis=0) - obj.min(axis=0)) * 0.5 + 0.02
        ax.set_xlim(c[0] - r, c[0] + r)
        ax.set_ylim(c[1] - r, c[1] + r)
        ax.set_zlim(c[2] - r, c[2] + r)

    fig.suptitle("GPD grasp on Aurora930 cloud (red=gripper, green=approach)")
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    print(f"saved {out_path}")


if __name__ == "__main__":
    main()
