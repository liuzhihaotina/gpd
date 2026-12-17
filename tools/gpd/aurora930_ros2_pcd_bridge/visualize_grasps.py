#!/usr/bin/env python3
"""Render GPD grasps to PNG, with matplotlib or OpenCV fallback."""
import os
import sys
import numpy as np

# Pillow fallback is default: system matplotlib may be ABI-incompatible with NumPy 2.
# Set AURORA_USE_MATPLOTLIB=1 only in compatible environments.
MATPLOTLIB_OK = False
MATPLOTLIB_ERROR = "disabled by default; use Pillow fallback"
plt = None
if os.environ.get("AURORA_USE_MATPLOTLIB") == "1":
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
        MATPLOTLIB_OK = True
        MATPLOTLIB_ERROR = None
    except Exception as exc:
        MATPLOTLIB_ERROR = exc

WORKSPACE = (0.159, 0.294, -0.325, -0.186, 0.608, 0.733)
HAND_DEPTH = 0.06
HAND_OUTER_DIAMETER = 0.12


def load_xyz(path):
    with open(path, "rb") as f:
        npts = 0
        while True:
            line = f.readline()
            if not line:
                break
            if line.startswith(b"POINTS"):
                npts = int(line.split()[1])
            if line.startswith(b"DATA"):
                break
        raw = f.read()
    if npts == 0:
        return np.empty((0, 3))
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected PCD stride {stride} (<12) for {npts} pts")
    buf = np.frombuffer(raw[:npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def crop_workspace(xyz, box, pad=0.05):
    xmin, xmax, ymin, ymax, zmin, zmax = box
    mask = ((xyz[:, 0] >= xmin - pad) & (xyz[:, 0] <= xmax + pad) &
            (xyz[:, 1] >= ymin - pad) & (xyz[:, 1] <= ymax + pad) &
            (xyz[:, 2] >= zmin - pad) & (xyz[:, 2] <= zmax + pad))
    return xyz[mask]


def draw_gripper(ax, pos, approach, binormal):
    hw = 0.5 * HAND_OUTER_DIAMETER
    left = pos - hw * binormal
    right = pos + hw * binormal
    left_tip = left + HAND_DEPTH * approach
    right_tip = right + HAND_DEPTH * approach
    for a, b in ((left, right), (left, left_tip), (right, right_tip)):
        ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color="red", linewidth=2.5)
    back = pos - 0.04 * approach
    ax.plot([back[0], pos[0]], [back[1], pos[1]], [back[2], pos[2]], color="green", linewidth=2.0)


def project2(v, center, scale, offset):
    q = ((v[:2] - center[:2]) * scale + np.array([300, 350])).astype(int)
    return offset + int(q[0]), int(q[1])


def render_opencv(obj, grasps, out_path, num_grasps):
    """Render three orthographic views with Pillow only."""
    from PIL import Image, ImageDraw

    canvas = Image.new("RGB", (1800, 720), (248, 248, 248))
    draw = ImageDraw.Draw(canvas)
    views = [("top", (0, 1, 2)), ("front", (0, 2, 1)), ("side", (1, 2, 0))]
    if len(obj) == 0:
        draw.text((40, 100), "No points", fill=(0, 0, 0))
        canvas.save(out_path)
        return
    for vi, (title, axes) in enumerate(views):
        offset = vi * 600
        pts = obj[:, list(axes)]
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        center = (lo + hi) / 2.0
        span = max(float((hi - lo).max()), 1e-6) * 1.15
        scale = 520.0 / span
        def project(v):
            q = ((v[:2] - center[:2]) * scale + np.array([300, 350])).astype(int)
            return offset + int(q[0]), int(q[1])
        draw.text((offset + 20, 20), title, fill=(0, 0, 0))
        for point in pts:
            x, y = project(point)
            if offset <= x < offset + 600 and 0 <= y < 720:
                draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=(100, 130, 80))
        for g in grasps[:num_grasps]:
            pos = np.array([g["px"], g["py"], g["pz"]])[list(axes)]
            approach = np.array([g["approach_x"], g["approach_y"], g["approach_z"]])[list(axes)]
            binormal = np.array([g["binormal_x"], g["binormal_y"], g["binormal_z"]])[list(axes)]
            left = project(pos - 0.06 * binormal)
            right = project(pos + 0.06 * binormal)
            left_tip = project(pos - 0.06 * binormal + 0.06 * approach)
            right_tip = project(pos + 0.06 * binormal + 0.06 * approach)
            draw.line((left, right), fill=(210, 70, 70), width=3)
            draw.line((left, left_tip), fill=(210, 70, 70), width=3)
            draw.line((right, right_tip), fill=(210, 70, 70), width=3)
            draw.line((project(pos - 0.04 * approach), project(pos)), fill=(40, 160, 40), width=3)
    canvas.save(out_path)
    print(f"saved {out_path} (Pillow fallback; matplotlib/OpenCV unavailable)")


def render_matplotlib(obj, grasps, out_path, num_grasps):
    views = [(20, -60), (90, -90), (0, 0)]
    titles = ["oblique", "top", "front"]
    fig = plt.figure(figsize=(18, 6))
    for i, ((elev, azim), title) in enumerate(zip(views, titles)):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        ax.scatter(obj[:, 0], obj[:, 1], obj[:, 2], s=2, c=obj[:, 2], cmap="viridis", alpha=0.5)
        for g in grasps[:num_grasps]:
            draw_gripper(
                ax,
                np.array([g["px"], g["py"], g["pz"]]),
                np.array([g["approach_x"], g["approach_y"], g["approach_z"]]),
                np.array([g["binormal_x"], g["binormal_y"], g["binormal_z"]]),
            )
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(f"{title} (best score={grasps[0]['score']:.1f})")
        ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
        c = obj.mean(axis=0); r = max(obj.max(axis=0) - obj.min(axis=0)) * 0.5 + 0.02
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    fig.suptitle("GPD grasp on Aurora930 cloud (red=gripper, green=approach)")
    fig.tight_layout(); fig.savefig(out_path, dpi=120)
    print(f"saved {out_path}")


def main():
    if len(sys.argv) < 4:
        raise SystemExit("usage: visualize_grasps.py cloud.pcd grasps.csv output.png [num_grasps]")
    pcd_path, csv_path, out_path = sys.argv[1:4]
    num_grasps = int(sys.argv[4]) if len(sys.argv) > 4 else 1
    xyz = load_xyz(pcd_path)
    obj = crop_workspace(xyz, WORKSPACE)
    if len(obj) == 0:
        obj = xyz
    print(f"loaded {len(xyz)} pts, {len(obj)} in workspace")
    grasps = np.atleast_1d(np.genfromtxt(csv_path, delimiter=",", names=True))
    if len(grasps) == 0:
        raise SystemExit("No grasps generated")
    if MATPLOTLIB_OK:
        render_matplotlib(obj, grasps, out_path, num_grasps)
    else:
        render_opencv(obj, grasps, out_path, num_grasps)


if __name__ == "__main__":
    main()
