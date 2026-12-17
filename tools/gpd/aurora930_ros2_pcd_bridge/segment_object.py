#!/usr/bin/env python3
"""Segment the Aurora930 cloud to find a graspable object region.

numpy-only pipeline (no sklearn/open3d):
  1. load XYZ from the binary PCD
  2. RANSAC-fit the dominant plane (table surface)
  3. compute signed distance of every point to that plane
  4. object candidates = points above table by obj_min_height ~ obj_max_height
  5. cluster candidates with voxel connected-components
  6. score clusters and print bounding boxes -> workspace crop for GPD

Why plane-residual instead of Z-axis slicing:
  When the camera is not perfectly vertical (common: 10-30° tilt), the table
  spans a wide Z range (e.g. 27 mm std) while a 37 mm wood block is buried
  in the noise. The signed distance to the fitted plane has std ~2 mm on the
  table surface, giving SNR ~18x for a 37 mm block.
"""
import argparse
import json
import sys
from pathlib import Path
import numpy as np

P = argparse.ArgumentParser(description="Segment a graspable object from a PCD.")
P.add_argument("pcd", nargs="?",
               default=str(Path(__file__).resolve().parent / "pcd/aurora930_1784982174_326000000.pcd"))
# ---- plane fitting ----
P.add_argument("--plane-thresh", type=float, default=0.006,
               help="RANSAC inlier distance for table plane (m)")
P.add_argument("--plane-iters", type=int, default=500,
               help="RANSAC iterations")
# ---- object height above table ----
P.add_argument("--obj-min-height", type=float, default=0.008,
               help="min object height above table plane (m); filters table noise")
P.add_argument("--obj-max-height", type=float, default=0.080,
               help="max object height above table plane (m); filters ceiling/walls")
# ---- clustering ----
P.add_argument("--voxel", type=float, default=0.015,
               help="cluster connectivity voxel size (m)")
P.add_argument("--min-pts", type=int, default=10,
               help="minimum points to count as a cluster")
P.add_argument("--max-object-size", type=float, default=0.06,
               help="max bounding-box dimension (m) to consider as a graspable object; "
                    "filters elongated noise. Set to ~2x expected object size.")
# ---- pre-filter ----
P.add_argument("--depth-min", type=float, default=0.10,
               help="depth pre-filter lower bound (m)")
P.add_argument("--depth-max", type=float, default=0.80,
               help="depth pre-filter upper bound (m)")
# ---- output ----
P.add_argument("--emit-workspace", action="store_true",
               help="print ONLY the 6 workspace numbers to stdout (logs -> stderr)")
P.add_argument("--emit-metadata", type=str,
               help="write chosen object bbox/size metadata as JSON")
P.add_argument("--object-height", type=float, default=None,
               help="known physical object height in meters; stored separately from observed cloud bbox")
ARGS = P.parse_args()
if ARGS.object_height is not None and not 0.001 <= ARGS.object_height <= 0.300:
    P.error("--object-height 必须在 0.001~0.300 m")
PCD = ARGS.pcd


def log(*a, **k):
    if ARGS.emit_workspace:
        print(*a, file=sys.stderr, **k)
    else:
        print(*a, **k)


# ---------------------------------------------------------------------------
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
    # PointXYZ stride is 12 or 16 bytes depending on PCL version
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected PCD stride {stride} for {npts} pts")
    buf = np.frombuffer(raw[:npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def ransac_plane(pts, thresh=0.006, iters=500):
    """Return (inlier_mask, unit_normal, d) for the dominant plane."""
    rng = np.random.default_rng(42)
    n = len(pts)
    best_mask, best_count = None, -1
    best_normal, best_d = None, None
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
        mask = dist < thresh
        c = int(mask.sum())
        if c > best_count:
            best_count = c
            best_mask = mask
            best_normal = normal
            best_d = d
    # ensure normal points toward camera (positive z side)
    if best_normal[2] < 0:
        best_normal = -best_normal
        best_d = -best_d
    return best_mask, best_normal, best_d


def signed_dist_to_plane(pts, normal, d):
    """Positive = above the plane (toward camera)."""
    return -(pts.dot(normal) + d)


def voxel_cluster(pts, voxel=0.015, min_pts=10):
    """Connected components over an occupied voxel grid (6-neighborhood)."""
    keys = np.floor(pts / voxel).astype(np.int64)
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

    for v, i in vox_set.items():
        for dx, dy, dz in [(1, 0, 0), (0, 1, 0), (0, 0, 1)]:
            nb = (v[0] + dx, v[1] + dy, v[2] + dz)
            j = vox_set.get(nb)
            if j is not None:
                union(i, j)

    roots = np.array([find(i) for i in range(nvox)])
    point_root = roots[inv]
    clusters = {}
    for lbl in np.unique(point_root):
        mask = point_root == lbl
        if int(mask.sum()) >= min_pts:
            clusters[lbl] = pts[mask]
    return list(clusters.values())


# ---------------------------------------------------------------------------
def main():
    pts = load_xyz(PCD)
    log(f"loaded {len(pts)} valid points")

    # 1. depth pre-filter (cheap: removes far background before heavy RANSAC)
    depth_mask = (pts[:, 2] >= ARGS.depth_min) & (pts[:, 2] <= ARGS.depth_max)
    pts = pts[depth_mask]
    log(f"depth pre-filter [{ARGS.depth_min:.2f}, {ARGS.depth_max:.2f}]m: "
        f"{len(pts)} pts remaining")

    if len(pts) < 50:
        log("too few points after pre-filter")
        if ARGS.emit_workspace:
            sys.exit(2)
        return

    # 2. RANSAC table plane
    table_mask, normal, d = ransac_plane(pts,
                                         thresh=ARGS.plane_thresh,
                                         iters=ARGS.plane_iters)
    table_pts = pts[table_mask]
    tilt_deg = float(np.degrees(np.arccos(np.clip(abs(normal[2]), 0, 1))))
    table_noise = float(table_pts[:, 2].std()) if len(table_pts) > 1 else 0.0
    plane_noise = float(signed_dist_to_plane(table_pts, normal, d).std()) if len(table_pts) > 1 else 0.0
    log(f"table plane: {table_mask.sum()} pts ({table_mask.mean()*100:.1f}%), "
        f"tilt={tilt_deg:.1f}°, z-std={table_noise*1000:.1f}mm, "
        f"plane-residual-std={plane_noise*1000:.1f}mm")

    # 3. signed distance to table plane → object candidates
    dist = signed_dist_to_plane(pts, normal, d)
    obj_mask = (dist >= ARGS.obj_min_height) & (dist <= ARGS.obj_max_height)
    obj_pts = pts[obj_mask]
    log(f"object candidates (height {ARGS.obj_min_height*1000:.0f}~"
        f"{ARGS.obj_max_height*1000:.0f}mm above table): {len(obj_pts)} pts")

    if len(obj_pts) < ARGS.min_pts:
        log("no object candidates found — try lowering --obj-min-height or "
            "checking camera/table geometry")
        if ARGS.emit_workspace:
            sys.exit(2)
        return

    # 4. cluster
    log(f"clustering (voxel={ARGS.voxel}m, min_pts={ARGS.min_pts})...")
    clusters = voxel_cluster(obj_pts, voxel=ARGS.voxel, min_pts=ARGS.min_pts)
    log(f"found {len(clusters)} clusters (>= {ARGS.min_pts} pts)")

    if not clusters:
        log("no cluster survived min_pts filter")
        if ARGS.emit_workspace:
            sys.exit(2)
        return

    # 5. score: prefer small-footprint, dense, close clusters (= graspable objects)
    scored = []
    for c in clusters:
        center = c.mean(axis=0)
        lo = c.min(axis=0)
        hi = c.max(axis=0)
        size = hi - lo          # XYZ bounding box
        depth = center[2]
        max_dim = size.max()
        fits_gripper = (size.min() < 0.40) and (max_dim < min(0.60, ARGS.max_object_size))
        
        # 木块特征：高度 1~4cm，xy 尺寸接近（立方体/长方体），点数适中（50~300）
        height_z = size[2]
        is_reasonable_height = 0.010 < height_z < 0.040  # 1~4cm
        is_cubic = (size[:2].min() / (size[:2].max() + 1e-6)) > 0.5  # xy 宽长比 >0.5
        is_reasonable_size = 50 < len(c) < 400  # 点数合理（排除大块手臂聚类）
        
        # 加权：合理物体加分，超大聚类降权
        bonus = 1.0
        if is_reasonable_height and is_cubic and is_reasonable_size:
            bonus = 3.0  # 符合木块特征，优先级×3
        elif len(c) > 250:
            bonus = 0.3  # 超大聚类（>250点），可能是手臂，降权
        
        # compact + dense + near = high score; 合理物体加权
        compactness = 1.0 / (max_dim + 1e-3)
        score = len(c) * compactness / (depth + 1e-6) * bonus
        scored.append((score, len(c), center, lo, hi, size, fits_gripper))

    scored.sort(key=lambda t: -t[0])
    pad = 0.05
    log("\n=== top clusters (by density/near) ===")
    for k, (score, n, center, lo, hi, size, fits) in enumerate(scored[:8]):
        lo2 = lo - pad
        hi2 = hi + pad
        log(f"[{k}] n={n:5d} center=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f}) "
            f"size=({size[0]*100:.1f}cm,{size[1]*100:.1f}cm,{size[2]*100:.1f}cm) "
            f"gripper_ok={fits}")
        log(f"     workspace = {lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} "
            f"{lo2[2]:.3f} {hi2[2]:.3f}")

    # 6. pick best cluster that fits gripper; fallback to top-scored
    choice = next((s for s in scored if s[6]), scored[0])
    _, n, center, lo, hi, size, fits = choice
    lo2 = lo - pad
    hi2 = hi + pad
    log("\n=== CHOSEN OBJECT ===")
    log(f"n={n} center=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f}) "
        f"size=({size[0]*100:.1f}cm,{size[1]*100:.1f}cm,{size[2]*100:.1f}cm)")
    ws = (f"{lo2[0]:.3f} {hi2[0]:.3f} {lo2[1]:.3f} {hi2[1]:.3f} "
          f"{lo2[2]:.3f} {hi2[2]:.3f}")
    log("\nGPD workspace (with 5 cm padding):")
    log(f"workspace = {ws}")
    if ARGS.emit_metadata:
        # `size`/observed_cloud_size are camera-axis extents of segmented points,
        # not guaranteed physical dimensions (occlusion/filtering/camera tilt).
        metadata = {
            "schema": "gpd-object-metadata-v2",
            "points": int(n),
            "center": [float(v) for v in center],
            "bbox_min": [float(v) for v in lo],
            "bbox_max": [float(v) for v in hi],
            "size": [float(v) for v in size],
            "observed_cloud_size": [float(v) for v in size],
            "observed_height_axis": "cloud_z",
            "measured_object_height": ARGS.object_height,
            "height_source": "manual" if ARGS.object_height is not None else "unknown",
            "workspace": [float(lo2[0]), float(hi2[0]), float(lo2[1]),
                          float(hi2[1]), float(lo2[2]), float(hi2[2])],
            "estimated_width": float(max(size[0], size[1])),
        }
        metadata_path = ARGS.emit_metadata
        with open(metadata_path, "w") as f:
            json.dump(metadata, f, indent=2)
            f.write("\n")
        log(f"object metadata = {metadata_path}")
    if ARGS.emit_workspace:
        print(ws)


if __name__ == "__main__":
    main()
