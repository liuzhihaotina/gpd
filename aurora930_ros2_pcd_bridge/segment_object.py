#!/usr/bin/env python3
"""Segment the Aurora930 cloud to find a graspable object region.

numpy-only pipeline (no sklearn/open3d):
  1. load XYZ from the binary PCD
  2. iteratively remove the few largest planes via RANSAC (floor / walls / table)
  3. cluster the remaining points with a voxel-grid connected-components method
  4. score clusters and print bounding boxes -> workspace crop for GPD
"""
import argparse
import numpy as np

# ---- tunables (CLI-overridable) ----
# Defaults are tuned for SPARSE clouds (~8k pts). For a small object like a
# wood block, the object itself has flat faces, so cap plane removal and keep
# min_frac high enough that we don't strip the object as a "plane".
P = argparse.ArgumentParser(description="Segment a graspable object from a PCD.")
P.add_argument("pcd", nargs="?",
               default="/ws/aurora930_ros2_pcd_bridge/pcd/aurora930_1783750_676951000.pcd")
P.add_argument("--max-planes", type=int, default=1,
               help="how many dominant planes (floor/table/wall) to strip")
P.add_argument("--min-frac", type=float, default=0.15,
               help="stop stripping once a 'plane' covers less than this fraction")
P.add_argument("--plane-thresh", type=float, default=0.006,
               help="RANSAC inlier distance (m); smaller keeps object edges")
P.add_argument("--voxel", type=float, default=0.02,
               help="cluster connectivity voxel size (m)")
P.add_argument("--min-pts", type=int, default=10,
               help="minimum points to count as a cluster")
P.add_argument("--depth-min", type=float, default=0.15,
               help="深度裁剪下界(m)，去掉太近的噪声")
P.add_argument("--depth-max", type=float, default=0.35,
               help="深度裁剪上界(m)，去掉远处墙壁等背景")
P.add_argument("--emit-workspace", action="store_true",
               help="print ONLY the 6 chosen-object workspace numbers to stdout "
                    "(all other logs go to stderr); for scripting")
ARGS = P.parse_args()
PCD = ARGS.pcd

# In emit mode, human-readable logs must not pollute stdout (the shell captures
# stdout to read the workspace numbers), so route them to stderr.
import sys as _sys
def log(*a, **k):
    if ARGS.emit_workspace:
        print(*a, file=_sys.stderr, **k)
    else:
        print(*a, **k)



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
    # Derive the byte stride from the payload: PointXYZ may be 12 bytes (x,y,z)
    # or 16 bytes (x,y,z + pad) depending on PCL version. First 12 are XYZ.
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected PCD stride {stride} (<12) for {npts} pts")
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


def remove_planes(pts, max_planes=3, min_frac=0.08, thresh=0.02):
    remaining = pts
    for i in range(max_planes):
        if len(remaining) < 500:
            break
        inliers = ransac_plane(remaining, thresh=thresh)
        frac = inliers.mean()
        if frac < min_frac:
            break
        log(f"  removed plane {i}: {int(inliers.sum())} pts ({frac*100:.1f}%)")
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
    log(f"loaded {len(pts)} valid points")

    # 深度裁剪：只保留 depth_min~depth_max 范围（去掉远处墙壁和太近噪声）
    depth_mask = (pts[:, 2] >= ARGS.depth_min) & (pts[:, 2] <= ARGS.depth_max)
    pts = pts[depth_mask]
    log(f"depth crop [{ARGS.depth_min:.2f}, {ARGS.depth_max:.2f}]m: {len(pts)} pts remaining")

    log(f"removing up to {ARGS.max_planes} dominant planes "
          f"(floor/walls/table, min_frac={ARGS.min_frac})...")
    obj_pts = remove_planes(pts, max_planes=ARGS.max_planes,
                            min_frac=ARGS.min_frac, thresh=ARGS.plane_thresh)
    log(f"points after plane removal: {len(obj_pts)}")

    log(f"clustering (voxel={ARGS.voxel}, min_pts={ARGS.min_pts})...")
    clusters = voxel_cluster(obj_pts, voxel=ARGS.voxel, min_pts=ARGS.min_pts)
    log(f"found {len(clusters)} clusters (>={ARGS.min_pts} pts)")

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
    log("\n=== top clusters (by density/near) ===")
    for k, (score, n, center, lo, hi, size, fits) in enumerate(scored[:8]):
        lo2 = lo - pad
        hi2 = hi + pad
        log(f"[{k}] n={n:6d} center=({center[0]:.2f},{center[1]:.2f},{center[2]:.2f}) "
              f"size=({size[0]:.2f},{size[1]:.2f},{size[2]:.2f}) "
              f"gripper_ok={fits}")
        log(f"     workspace = {lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} "
              f"{lo2[2]:.3f} {hi2[2]:.3f}")


    # choose best cluster that fits gripper; else the top one
    choice = next((s for s in scored if s[6]), scored[0] if scored else None)
    if choice is None:
        log("no cluster found")
        if ARGS.emit_workspace:
            _sys.exit(2)  # signal "nothing found" to the calling script
        return
    _, n, center, lo, hi, size, fits = choice
    pad = 0.05
    lo2 = lo - pad
    hi2 = hi + pad
    log("\n=== CHOSEN OBJECT ===")
    log(f"n={n} center=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f}) "
          f"size=({size[0]:.3f},{size[1]:.3f},{size[2]:.3f})")
    ws = f"{lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} {lo2[2]:.3f} {hi2[2]:.3f}"
    log("\nGPD workspace line (with 5cm padding):")
    log(f"workspace = {ws}")
    if ARGS.emit_workspace:
        # The ONLY thing on stdout: the 6 numbers, for the shell to capture.
        print(ws)


if __name__ == "__main__":
    main()
