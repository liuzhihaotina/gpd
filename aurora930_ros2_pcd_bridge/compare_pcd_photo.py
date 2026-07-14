#!/usr/bin/env python3
"""Side-by-side compare a PCD cloud with its matching RGB photo (offline PNG).

Why this exists: PCL's VTK viewer segfaults on some Mesa/Intel setups, so we
render offline with matplotlib's Agg backend (pure CPU, no display / OpenGL).
Pairing the cloud with the camera photo lets you eyeball *where* the cloud is
sparse, noisy, or has holes relative to what the camera actually saw, so you
can decide what to fix next (exposure, laser power, filtering, range clip...).

The bridge node names each pair after the point cloud timestamp:
  aurora930_<sec>_<nsec>.pcd  <->  aurora930_<sec>_<nsec>.png

Usage:
  # explicit pair
  python3 compare_pcd_photo.py <cloud.pcd> [photo.png] [out.png]

  # newest pair in a directory
  python3 compare_pcd_photo.py --dir pcd
  python3 compare_pcd_photo.py --dir pcd --all      # every pair -> out/
"""
import argparse
import os
import sys
import glob

import numpy as np
import matplotlib

matplotlib.use("Agg")  # offline rendering, no display / OpenGL
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (registers 3d projection)
import matplotlib.image as mpimg


def load_xyz(path):
    """Read XYZ from a binary PCD (stride auto-detected: 12 or 16 bytes)."""
    with open(path, "rb") as f:
        npts = 0
        fields = None
        while True:
            line = f.readline()
            if not line:
                break
            if line.startswith(b"FIELDS"):
                fields = line.split()[1:]
            if line.startswith(b"POINTS"):
                npts = int(line.split()[1])
            if line.startswith(b"DATA"):
                data_fmt = line.split()[1]
                break
        if data_fmt.strip() != b"binary":
            raise ValueError(f"only binary PCD supported, got {data_fmt!r}")
        raw = f.read()
    if npts == 0:
        return np.empty((0, 3))
    # Derive the byte stride from the actual payload instead of assuming a
    # fixed layout: PointXYZ may be written as 12 bytes (x,y,z) or 16 bytes
    # (x,y,z + pad) depending on PCL version. First 12 bytes are always XYZ.
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected PCD stride {stride} (<12) for {npts} pts")
    buf = np.frombuffer(raw[: npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    good = np.isfinite(xyz).all(axis=1)
    return xyz[good]


def cloud_stats(xyz):
    """Quick quality signals printed on the figure."""
    if len(xyz) == 0:
        return "empty cloud"
    mins = xyz.min(axis=0)
    maxs = xyz.max(axis=0)
    dims = maxs - mins
    # nearest-neighbor density proxy: median spacing on a random subsample
    n = min(2000, len(xyz))
    idx = np.random.default_rng(0).choice(len(xyz), n, replace=False)
    sub = xyz[idx]
    # brute-force nearest neighbor distance (n<=2000 so this is cheap)
    d = np.linalg.norm(sub[:, None, :] - sub[None, :, :], axis=2)
    np.fill_diagonal(d, np.inf)
    nn = d.min(axis=1)
    med_spacing = float(np.median(nn))
    return (
        f"points: {len(xyz):,}\n"
        f"x: [{mins[0]:.3f}, {maxs[0]:.3f}]  ({dims[0]*100:.1f} cm)\n"
        f"y: [{mins[1]:.3f}, {maxs[1]:.3f}]  ({dims[1]*100:.1f} cm)\n"
        f"z: [{mins[2]:.3f}, {maxs[2]:.3f}]  ({dims[2]*100:.1f} cm)\n"
        f"median nn spacing: {med_spacing*1000:.2f} mm"
    )


def guess_photo(pcd_path):
    """<name>.pcd -> <name>.png next to it, if it exists."""
    cand = os.path.splitext(pcd_path)[0] + ".png"
    return cand if os.path.exists(cand) else None


def render(pcd_path, photo_path, out_path):
    xyz = load_xyz(pcd_path)
    stats = cloud_stats(xyz)
    print(f"{os.path.basename(pcd_path)}: {len(xyz)} pts")

    # Layout: photo | oblique | top  (+ stats text under photo)
    fig = plt.figure(figsize=(20, 7))

    # --- photo pane ---
    ax_img = fig.add_subplot(1, 3, 1)
    if photo_path and os.path.exists(photo_path):
        ax_img.imshow(mpimg.imread(photo_path))
        ax_img.set_title(f"photo\n{os.path.basename(photo_path)}")
    else:
        ax_img.text(0.5, 0.5, "no matching photo", ha="center", va="center")
        ax_img.set_title("photo (missing)")
    ax_img.axis("off")
    ax_img.text(
        0.0, -0.02, stats, transform=ax_img.transAxes, va="top", ha="left",
        family="monospace", fontsize=9,
    )

    # --- point cloud panes (color = depth Z) ---
    views = [((20, -60), "cloud: oblique"), ((90, -90), "cloud: top-down")]
    for i, ((elev, azim), title) in enumerate(views):
        ax = fig.add_subplot(1, 3, i + 2, projection="3d")
        if len(xyz):
            ax.scatter(
                xyz[:, 0], xyz[:, 1], xyz[:, 2],
                s=1.5, c=xyz[:, 2], cmap="viridis", alpha=0.6,
            )
            c = xyz.mean(axis=0)
            r = max(xyz.max(axis=0) - xyz.min(axis=0)) * 0.5 + 0.02
            ax.set_xlim(c[0] - r, c[0] + r)
            ax.set_ylim(c[1] - r, c[1] + r)
            ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title)
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")

    fig.suptitle(
        f"PCD vs photo  |  {os.path.basename(pcd_path)}  "
        f"(color = depth Z, viridis)"
    )
    fig.tight_layout()
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    print(f"saved {out_path}")


def newest_pcd(directory):
    pcds = glob.glob(os.path.join(directory, "*.pcd"))
    # skip *_raw.pcd so the pair matches the saved photo basename
    pcds = [p for p in pcds if not p.endswith("_raw.pcd")]
    if not pcds:
        sys.exit(f"no .pcd files in {directory}")
    return max(pcds, key=os.path.getmtime)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pcd", nargs="?", help="path to a .pcd file")
    ap.add_argument("photo", nargs="?", help="matching photo (default: <pcd>.png)")
    ap.add_argument("out", nargs="?", help="output PNG (default: <pcd>_compare.png)")
    ap.add_argument("--dir", help="pick newest pair from this directory")
    ap.add_argument("--all", action="store_true",
                    help="with --dir: render every pcd -> <dir>/compare/")
    args = ap.parse_args()

    if args.dir and args.all:
        out_dir = os.path.join(args.dir, "compare")
        os.makedirs(out_dir, exist_ok=True)
        pcds = sorted(p for p in glob.glob(os.path.join(args.dir, "*.pcd"))
                      if not p.endswith("_raw.pcd"))
        if not pcds:
            sys.exit(f"no .pcd files in {args.dir}")
        for p in pcds:
            base = os.path.splitext(os.path.basename(p))[0]
            render(p, guess_photo(p), os.path.join(out_dir, base + "_compare.png"))
        return

    pcd_path = args.pcd or (newest_pcd(args.dir) if args.dir else None)
    if not pcd_path:
        ap.error("give a .pcd path or --dir")

    photo_path = args.photo or guess_photo(pcd_path)
    out_path = args.out or (os.path.splitext(pcd_path)[0] + "_compare.png")
    render(pcd_path, photo_path, out_path)


if __name__ == "__main__":
    main()
