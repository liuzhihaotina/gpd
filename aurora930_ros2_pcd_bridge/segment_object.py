#!/usr/bin/env python3
"""Segment the Aurora930 cloud to find a graspable object region.

numpy-only pipeline (no sklearn/open3d):
  1. load XYZ from the binary PCD
  2. iteratively remove the few largest planes via RANSAC (floor / walls / table)
  3. cluster the remaining points with a voxel-grid connected-components method
  4. score clusters and print bounding boxes -> workspace crop for GPD
"""
import sys
import numpy as np

# PCD path: first CLI arg, or the sample cloud by default.
PCD = sys.argv[1] if len(sys.argv) > 1 else (
    "/ws/aurora930_ros2_pcd_bridge/pcd/aurora930_1783750_676951000.pcd"
)



def load_xyz(path):
    with open(path, "rb") as f:
        while True:
            line = f.readline()
            if line.startswith(b"POINTS"):
                npts = int(line.split()[1])
            if line.startswith(b"DATA"):
                break
        raw = f.read()
    stride = 16  # x,y,z float + 4 pad
    buf = np.frombuffer(raw[: npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    good = np.isfinite(xyz).all(axis=1)
    return xyz[good]


def ransac_plane(pts, thresh=0.02, iters=200, rng=None):
    rng = rng or np.random.default_rng(0)
    n = len(pts)
    best_inliers = None
    best_count = -1
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        p0, p1, p2 = pts[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        nn = np.linalg.norm(normal)
        if nn < 1e-9:
            continue
        normal = normal / nn
        d = -normal.dot(p0)
        dist = np.abs(pts.dot(normal) + d)
        inliers = dist < thresh
        c = int(inliers.sum())
        if c > best_count:
            best_count = c
            best_inliers = inliers
    return best_inliers


def remove_planes(pts, max_planes=3, min_frac=0.08):
    remaining = pts
    for i in range(max_planes):
        if len(remaining) < 1000:
            break
        inliers = ransac_plane(remaining)
        frac = inliers.mean()
        if frac < min_frac:
            break
        print(f"  removed plane {i}: {int(inliers.sum())} pts ({frac*100:.1f}%)")
        remaining = remaining[~inliers]
    return remaining


def voxel_cluster(pts, voxel=0.03, min_pts=150):
    """Connected components over an occupied voxel grid (6-neighborhood)."""
    keys = np.floor(pts / voxel).astype(np.int64)
    # map each point to a voxel id
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    vox_set = {tuple(v): i for i, v in enumerate(uniq)}
    nvox = len(uniq)
    parent = list(range(nvox))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    neighbors = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
    for v, i in vox_set.items():
        for dx, dy, dz in neighbors:
            nb = (v[0] + dx, v[1] + dy, v[2] + dz)
            j = vox_set.get(nb)
            if j is not None:
                union(i, j)

    # group points by root voxel label
    roots = np.array([find(i) for i in range(nvox)])
    point_root = roots[inv]
    clusters = {}
    for lbl in np.unique(point_root):
        mask = point_root == lbl
        if int(mask.sum()) >= min_pts:
            clusters[lbl] = pts[mask]
    return list(clusters.values())


def main():
    pts = load_xyz(PCD)
    print(f"loaded {len(pts)} valid points")
    print("removing dominant planes (floor/walls/table)...")
    obj_pts = remove_planes(pts)
    print(f"points after plane removal: {len(obj_pts)}")

    print("clustering...")
    clusters = voxel_cluster(obj_pts)
    print(f"found {len(clusters)} clusters (>=150 pts)")

    scored = []
    for c in clusters:
        center = c.mean(axis=0)
        lo = c.min(axis=0)
        hi = c.max(axis=0)
        size = hi - lo
        depth = center[2]
        # graspable object heuristic: reasonable physical size, closer is better
        max_dim = size.max()
        fits_gripper = size.min() < 0.4 and max_dim < 0.6
        score = len(c) / depth  # dense + near = high
        scored.append((score, len(c), center, lo, hi, size, fits_gripper))

    scored.sort(key=lambda t: -t[0])
    pad = 0.05
    print("\n=== top clusters (by density/near) ===")
    for k, (score, n, center, lo, hi, size, fits) in enumerate(scored[:8]):
        lo2 = lo - pad
        hi2 = hi + pad
        print(f"[{k}] n={n:6d} center=({center[0]:.2f},{center[1]:.2f},{center[2]:.2f}) "
              f"size=({size[0]:.2f},{size[1]:.2f},{size[2]:.2f}) "
              f"gripper_ok={fits}")
        print(f"     workspace = {lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} "
              f"{lo2[2]:.3f} {hi2[2]:.3f}")


    # choose best cluster that fits gripper; else the top one
    choice = next((s for s in scored if s[6]), scored[0] if scored else None)
    if choice is None:
        print("no cluster found")
        return
    _, n, center, lo, hi, size, fits = choice
    pad = 0.05
    lo2 = lo - pad
    hi2 = hi + pad
    print("\n=== CHOSEN OBJECT ===")
    print(f"n={n} center=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f}) "
          f"size=({size[0]:.3f},{size[1]:.3f},{size[2]:.3f})")
    print("\nGPD workspace line (with 5cm padding):")
    print(f"workspace = {lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} "
          f"{lo2[2]:.3f} {hi2[2]:.3f}")


if __name__ == "__main__":
    main()
