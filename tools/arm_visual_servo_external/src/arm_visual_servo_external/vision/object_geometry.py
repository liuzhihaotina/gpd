"""Object-agnostic tabletop geometry from an XYZ point cloud.

Pure NumPy; no ROS, camera, robot, serial or motion. The module separates:
  plane -> object-height band -> voxel clusters -> 2D min-area rectangle OBB.

The OBB is computed in the cloud frame. It is not a robot pose and cannot
authorize a grasp. No colour/object-specific threshold is used.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Iterable

import numpy as np


@dataclass(frozen=True)
class PlaneModel:
    normal_xyz: tuple
    offset: float
    point_xyz: tuple
    inlier_count: int
    inlier_ratio: float
    residual_std_m: float

    def to_dict(self) -> dict:
        return {
            'normal_xyz': list(self.normal_xyz),
            'offset': float(self.offset),
            'point_xyz': list(self.point_xyz),
            'inlier_count': int(self.inlier_count),
            'inlier_ratio': float(self.inlier_ratio),
            'residual_std_m': float(self.residual_std_m),
        }


@dataclass(frozen=True)
class OBBModel:
    center_xyz: tuple
    top_center_xyz: tuple
    long_axis_xyz: tuple
    short_axis_xyz: tuple
    plane_normal_xyz: tuple
    long_side_m: float
    short_side_m: float
    height_m: float
    yaw_in_plane_deg: float
    yaw_camera_xy_deg: float
    footprint_area_m2: float
    point_count: int
    top_point_fraction: float
    height_p95_m: float
    height_p05_m: float

    def to_dict(self) -> dict:
        return {
            'center_xyz': list(self.center_xyz),
            'top_center_xyz': list(self.top_center_xyz),
            'long_axis_xyz': list(self.long_axis_xyz),
            'short_axis_xyz': list(self.short_axis_xyz),
            'plane_normal_xyz': list(self.plane_normal_xyz),
            'long_side_m': float(self.long_side_m),
            'short_side_m': float(self.short_side_m),
            'height_m': float(self.height_m),
            'yaw_in_plane_deg': float(self.yaw_in_plane_deg),
            'yaw_camera_xy_deg': float(self.yaw_camera_xy_deg),
            'footprint_area_m2': float(self.footprint_area_m2),
            'point_count': int(self.point_count),
            'top_point_fraction': float(self.top_point_fraction),
            'height_p95_m': float(self.height_p95_m),
            'height_p05_m': float(self.height_p05_m),
        }


def read_pcd_xyz(path: str | Path, *, depth_min: float = 0.05,
                 depth_max: float = 1.5) -> tuple[np.ndarray, dict]:
    """Read XYZ from an ASCII or binary PCD. Returns finite points + metadata."""
    path = Path(path)
    with path.open('rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f'{path}: PCD header ended before DATA')
            text = line.decode('ascii', 'replace').strip()
            if not text or text.startswith('#'):
                continue
            key, _, value = text.partition(' ')
            header[key.upper()] = value.strip()
            if key.upper() == 'DATA':
                break
        data_offset = f.tell()
        raw = f.read()
    fields = header.get('FIELDS', '').split()
    sizes = [int(v) for v in header.get('SIZE', '').split()]
    types = header.get('TYPE', '').split()
    counts = [int(v) for v in header.get('COUNT', '1' * len(fields)).split()]
    npts = int(header.get('POINTS', '0'))
    data = header.get('DATA', '').lower()
    if not {'x', 'y', 'z'}.issubset(fields):
        raise ValueError(f'{path}: PCD must contain x,y,z fields')
    if len(fields) != len(sizes) or len(fields) != len(types) or len(fields) != len(counts):
        raise ValueError(f'{path}: malformed PCD field metadata')
    code = {'F': 'f', 'U': 'u', 'I': 'i'}
    formats = []
    offsets = []
    offset = 0
    for name, size, typ, count in zip(fields, sizes, types, counts):
        if typ not in code:
            raise ValueError(f'{path}: unsupported PCD type {typ}')
        base = code[typ] + str(size)
        formats.append(base if count == 1 else f'({count},){base}')
        offsets.append(offset)
        offset += size * count
    stride = offset
    if data == 'ascii':
        values = np.loadtxt(raw.decode('ascii').splitlines(), ndmin=2)
        xyz = values[:, [fields.index('x'), fields.index('y'), fields.index('z')]]
    elif data == 'binary':
        if npts <= 0:
            raise ValueError(f'{path}: invalid POINTS={npts}')
        if len(raw) < npts * stride:
            raise ValueError(f'{path}: truncated binary PCD')
        # PCL can write PointXYZ as a 16-byte record while the PCD header still
        # declares only x/y/z. Infer the actual record stride from the payload.
        payload_stride = len(raw) // npts
        if payload_stride >= stride and len(raw) % npts == 0:
            stride = payload_stride
        dtype = np.dtype({'names': fields, 'formats': formats,
                          'offsets': offsets, 'itemsize': stride})
        records = np.frombuffer(raw[:npts * stride], dtype=dtype)
        xyz = np.column_stack([records['x'], records['y'], records['z']])
    else:
        raise ValueError(f'{path}: unsupported DATA={data}')
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    finite = np.isfinite(xyz).all(axis=1)
    depth = finite & (xyz[:, 2] >= depth_min) & (xyz[:, 2] <= depth_max)
    return xyz[depth], {
        'path': str(path), 'bytes': path.stat().st_size,
        'fields': fields, 'points_in_file': int(npts),
        'points_finite_in_depth': int(depth.sum()),
        'depth_range_m': [depth_min, depth_max],
    }


def fit_plane_ransac(points: np.ndarray, *, threshold: float = 0.006,
                     iterations: int = 500, seed: int = 42) -> PlaneModel | None:
    """RANSAC dominant plane. Normal is oriented toward the camera origin."""
    pts = np.asarray(points, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) < 3 or threshold <= 0 or iterations < 1:
        return None
    rng = np.random.default_rng(seed)
    best_mask = None
    best_count = -1
    best_normal = None
    best_d = None
    for _ in range(int(iterations)):
        idx = rng.choice(len(pts), 3, replace=False)
        p0, p1, p2 = pts[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -float(normal @ p0)
        count = int((np.abs(pts @ normal + d) < threshold).sum())
        if count > best_count:
            best_count = count
            best_mask = np.abs(pts @ normal + d) < threshold
            best_normal = normal
            best_d = d
    if best_mask is None or best_count < 3:
        return None
    # Camera optical frame origin is the camera. Orient the plane so d > 0
    # (origin on the positive side); then n.p + d is positive for points
    # between the table and the camera. If the plane passes near the origin,
    # fall back to +Z orientation.
    if best_d < 0 or (abs(best_d) < 1e-12 and best_normal[2] < 0):
        best_normal = -best_normal
        best_d = -best_d
    inliers = pts[best_mask]
    residual = inliers @ best_normal + best_d
    plane_point = -best_d * best_normal
    return PlaneModel(
        normal_xyz=tuple(float(v) for v in best_normal),
        offset=float(best_d),
        point_xyz=tuple(float(v) for v in plane_point),
        inlier_count=int(best_count),
        inlier_ratio=float(best_count / len(pts)),
        residual_std_m=float(np.sqrt(np.mean(residual ** 2))),
    )


def signed_heights(points: np.ndarray, plane: PlaneModel) -> np.ndarray:
    """Positive height from the support plane toward the camera."""
    pts = np.asarray(points, dtype=np.float64)
    return pts @ np.asarray(plane.normal_xyz) + float(plane.offset)


def voxel_clusters(points: np.ndarray, *, voxel: float = 0.012,
                   min_points: int = 20) -> list[np.ndarray]:
    """6-connected occupied-voxel components; deterministic output order."""
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) == 0 or voxel <= 0:
        return []
    keys = np.floor(pts / voxel).astype(np.int64)
    unique, inverse = np.unique(keys, axis=0, return_inverse=True)
    lookup = {tuple(v): i for i, v in enumerate(unique)}
    parent = list(range(len(unique)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    for v, i in lookup.items():
        for delta in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            j = lookup.get((v[0] + delta[0], v[1] + delta[1], v[2] + delta[2]))
            if j is not None:
                union(i, j)
    roots = np.asarray([find(i) for i in range(len(unique))])
    point_roots = roots[inverse]
    clusters = []
    for root in np.unique(point_roots):
        mask = point_roots == root
        if int(mask.sum()) >= min_points:
            clusters.append(pts[mask])
    clusters.sort(key=lambda c: (-len(c), float(np.mean(c[:, 2]))))
    return clusters


def _convex_hull(points_2d: np.ndarray) -> np.ndarray:
    pts = np.unique(np.round(np.asarray(points_2d, dtype=np.float64), 12), axis=0)
    if len(pts) <= 2:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.asarray(lower[:-1] + upper[:-1])


def min_area_rectangle(points_2d: np.ndarray) -> dict:
    """Minimum-area rectangle by 0.5-degree hull sweep, then local refine."""
    pts = np.asarray(points_2d, dtype=np.float64)
    hull = _convex_hull(pts)
    if len(hull) < 3:
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        center = (lo + hi) / 2
        return {'center_xy': center, 'axes_xy': np.eye(2),
                'extents': hi - lo, 'angle_deg': 0.0,
                'area': float(np.prod(hi - lo)), 'hull_points': len(hull)}
    best = None
    for angle in np.arange(0.0, 90.0, 0.5):
        theta = math.radians(angle)
        c, s = math.cos(theta), math.sin(theta)
        rot = np.asarray([[c, s], [-s, c]])
        local = hull @ rot.T
        lo, hi = local.min(axis=0), local.max(axis=0)
        area = float(np.prod(hi - lo))
        if best is None or area < best['area'] - 1e-15:
            best = {'angle': angle, 'lo': lo, 'hi': hi, 'area': area}
    # local refine around best angle
    for angle in np.arange(best['angle'] - 0.5, best['angle'] + 0.51, 0.05):
        theta = math.radians(angle)
        c, s = math.cos(theta), math.sin(theta)
        rot = np.asarray([[c, s], [-s, c]])
        local = hull @ rot.T
        lo, hi = local.min(axis=0), local.max(axis=0)
        area = float(np.prod(hi - lo))
        if area < best['area'] - 1e-15:
            best = {'angle': angle, 'lo': lo, 'hi': hi, 'area': area}
    theta = math.radians(best['angle'])
    c, s = math.cos(theta), math.sin(theta)
    rot = np.asarray([[c, s], [-s, c]])
    center_local = (best['lo'] + best['hi']) / 2
    center = rot.T @ center_local
    axes = rot.T  # columns: local u, local v in original 2D
    extents = best['hi'] - best['lo']
    if extents[0] < extents[1]:
        axes = np.column_stack([axes[:, 1], axes[:, 0]])
        extents = extents[::-1]
        best['angle'] += 90.0
    return {'center_xy': center, 'axes_xy': axes,
            'extents': extents, 'angle_deg': best['angle'] % 180.0,
            'area': float(best['area']), 'hull_points': len(hull)}


def fit_obb(points: np.ndarray, plane: PlaneModel, *,
            height_percentiles: tuple[float, float] = (5.0, 95.0)) -> OBBModel | None:
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 3:
        return None
    n = np.asarray(plane.normal_xyz, dtype=np.float64)
    n /= np.linalg.norm(n)
    ref = np.asarray([1.0, 0.0, 0.0])
    if abs(float(ref @ n)) > 0.9:
        ref = np.asarray([0.0, 1.0, 0.0])
    e1 = ref - n * float(ref @ n)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    origin = np.asarray(plane.point_xyz, dtype=np.float64)
    rel = pts - origin
    uv = np.column_stack([rel @ e1, rel @ e2])
    heights = rel @ n
    p_lo, p_hi = height_percentiles
    h05 = float(np.percentile(heights, p_lo))
    h95 = float(np.percentile(heights, p_hi))
    # Tabletop objects sit on the support plane: physical height is the top
    # surface above the plane. p05 is retained as a diagnostic only; subtracting
    # it would bias height low when the lower side is occluded or removed by the
    # object-height band.
    height = max(0.0, h95)
    rect = min_area_rectangle(uv)
    center_uv = rect['center_xy']
    axes_uv = rect['axes_xy']
    # convert 2D axes to 3D
    a1 = axes_uv[0, 0] * e1 + axes_uv[1, 0] * e2
    a2 = axes_uv[0, 1] * e1 + axes_uv[1, 1] * e2
    a1 /= np.linalg.norm(a1)
    a2 /= np.linalg.norm(a2)
    mid_height = height / 2.0
    center = origin + center_uv[0] * e1 + center_uv[1] * e2 + mid_height * n
    top = origin + center_uv[0] * e1 + center_uv[1] * e2 + h95 * n
    top_fraction = float(np.mean(heights >= h95 - max(0.003, 0.15 * height))) if height > 0 else 0.0
    return OBBModel(
        center_xyz=tuple(float(v) for v in center),
        top_center_xyz=tuple(float(v) for v in top),
        long_axis_xyz=tuple(float(v) for v in a1),
        short_axis_xyz=tuple(float(v) for v in a2),
        plane_normal_xyz=tuple(float(v) for v in n),
        long_side_m=float(max(rect['extents'])),
        short_side_m=float(min(rect['extents'])),
        height_m=float(height),
        yaw_in_plane_deg=float(rect['angle_deg']),
        yaw_camera_xy_deg=float(math.degrees(math.atan2(a1[1], a1[0])) % 180.0),
        footprint_area_m2=float(rect['area']),
        point_count=int(len(pts)),
        top_point_fraction=top_fraction,
        height_p95_m=float(h95),
        height_p05_m=float(h05),
    )


def _camera_matrix(camera_k) -> np.ndarray:
    """Return a finite 3x3 intrinsic matrix from 3x3, 9-value, or fx/fy/cx/cy."""
    values = np.asarray(camera_k, dtype=np.float64).reshape(-1)
    if values.size == 4:
        fx, fy, cx, cy = values
        k = np.asarray([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    elif values.size == 9:
        k = values.reshape(3, 3)
    else:
        raise ValueError('camera_k must be 3x3, 9 values, or fx/fy/cx/cy')
    if not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
        raise ValueError('camera_k must contain finite fx>0 and fy>0')
    return k


def project_camera_points(points: np.ndarray, camera_k) -> np.ndarray:
    """Project camera-frame XYZ points to pixels. Invalid/behind points are NaN."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError('points must be Nx3')
    k = _camera_matrix(camera_k)
    z = pts[:, 2]
    valid = z > 1e-9
    uv = np.full((len(pts), 2), np.nan, dtype=np.float64)
    uv[valid, 0] = k[0, 0] * pts[valid, 0] / z[valid] + k[0, 2]
    uv[valid, 1] = k[1, 1] * pts[valid, 1] / z[valid] + k[1, 2]
    return uv


def project_obb_top(obb: dict, camera_k) -> np.ndarray | None:
    """Project the four top-face corners of an OBB dict to pixels."""
    center = np.asarray(obb['top_center_xyz'], dtype=np.float64)
    a1 = np.asarray(obb['long_axis_xyz'], dtype=np.float64)
    a2 = np.asarray(obb['short_axis_xyz'], dtype=np.float64)
    hl = float(obb['long_side_m']) / 2.0
    hs = float(obb['short_side_m']) / 2.0
    corners = np.asarray([
        center - a1 * hl - a2 * hs,
        center + a1 * hl - a2 * hs,
        center + a1 * hl + a2 * hs,
        center - a1 * hl + a2 * hs,
    ])
    uv = project_camera_points(corners, camera_k)
    return uv if np.isfinite(uv).all() else None


def _bbox_uv(poly: np.ndarray) -> np.ndarray:
    return np.asarray([poly[:, 0].min(), poly[:, 1].min(),
                       poly[:, 0].max(), poly[:, 1].max()], dtype=np.float64)


def _bbox_area(bbox: np.ndarray) -> float:
    return float(max(0.0, bbox[2] - bbox[0]) * max(0.0, bbox[3] - bbox[1]))


def _intersection_area(a: np.ndarray, b: np.ndarray) -> float:
    x0, y0 = max(float(a[0]), float(b[0])), max(float(a[1]), float(b[1]))
    x1, y1 = min(float(a[2]), float(b[2])), min(float(a[3]), float(b[3]))
    return float(max(0.0, x1 - x0) * max(0.0, y1 - y0))


def _point_in_polygon(point, poly: np.ndarray) -> bool:
    """Ray-casting point-in-polygon test; works for convex/concave polygons."""
    x, y = float(point[0]), float(point[1])
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = float(poly[i, 0]), float(poly[i, 1])
        xj, yj = float(poly[j, 0]), float(poly[j, 1])
        crosses = ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / (yj - yi + 1e-15) + xi)
        if crosses:
            inside = not inside
        j = i
    return inside


def select_target_row(rows: list[dict], camera_k, *,
                      seed_uv=None, roi_uv=None,
                      max_seed_distance_px: float = 45.0,
                      min_roi_overlap: float = 0.05) -> tuple[dict | None, dict]:
    """Select a cluster row by an image-space seed or ROI.

    This is an explicit target selector, not a semantic detector. A seed/ROI
    outside all projected OBB top faces is rejected unless it is within
    ``max_seed_distance_px`` of a projected top center (reported as a warning).
    The selected row still needs quality/pipeline gates before any motion.
    """
    k = _camera_matrix(camera_k)
    if (seed_uv is None) == (roi_uv is None):
        raise ValueError('provide exactly one of seed_uv or roi_uv')
    candidates = []
    for row in rows:
        obb = row.get('obb')
        if not obb:
            continue
        poly = project_obb_top(obb, k)
        if poly is None:
            continue
        bbox = _bbox_uv(poly)
        center_uv = np.asarray(obb['top_center_xyz'], dtype=np.float64)
        center_px = project_camera_points(center_uv[None, :], k)[0]
        candidates.append((row, poly, bbox, center_px))
    if not candidates:
        return None, {'mode': 'seed' if seed_uv is not None else 'roi',
                      'reason': 'no_projectable_obb', 'selected_index': None}

    if seed_uv is not None:
        seed = np.asarray(seed_uv, dtype=np.float64).reshape(2)
        inside = []
        nearest = []
        for row, poly, bbox, center_px in candidates:
            dist = float(np.linalg.norm(center_px - seed))
            item = (row, poly, bbox, center_px, dist)
            if _point_in_polygon(seed, poly):
                inside.append((_bbox_area(bbox), dist, item))
            nearest.append((dist, item))
        if inside:
            _, dist, (row, poly, bbox, center_px, _) = min(inside, key=lambda v: (v[0], v[1]))
            info = {'mode': 'seed', 'seed_uv': seed.tolist(),
                    'selected_index': int(row['index']),
                    'top_bbox_uv': bbox.tolist(),
                    'top_polygon_uv': poly.tolist(),
                    'seed_inside': True, 'distance_px': dist,
                    'reason': 'seed_inside_top_rectangle'}
            return row, info
        nearest.sort(key=lambda v: v[0])
        dist, (row, poly, bbox, center_px, _) = nearest[0]
        if dist <= max_seed_distance_px:
            info = {'mode': 'seed_nearest', 'seed_uv': seed.tolist(),
                    'selected_index': int(row['index']),
                    'top_bbox_uv': bbox.tolist(),
                    'top_polygon_uv': poly.tolist(),
                    'seed_inside': False, 'distance_px': dist,
                    'reason': 'nearest_top_center_within_distance',
                    'warning': 'seed was not inside the top rectangle'}
            return row, info
        return None, {'mode': 'seed', 'seed_uv': seed.tolist(),
                      'selected_index': None,
                      'nearest_distance_px': dist,
                      'reason': 'seed_not_inside_or_near_top_rectangle'}

    roi = np.asarray(roi_uv, dtype=np.float64).reshape(4)
    roi = np.asarray([min(roi[0], roi[2]), min(roi[1], roi[3]),
                      max(roi[0], roi[2]), max(roi[1], roi[3])])
    roi_area = _bbox_area(roi)
    matches = []
    for row, poly, bbox, center_px in candidates:
        inter = _intersection_area(bbox, roi)
        if inter <= 0:
            continue
        smaller = min(_bbox_area(bbox), roi_area)
        overlap = inter / smaller if smaller > 0 else 0.0
        center_inside = bool(roi[0] <= center_px[0] <= roi[2]
                             and roi[1] <= center_px[1] <= roi[3])
        matches.append((overlap, center_inside, _bbox_area(bbox), row, poly, bbox, center_px))
    if not matches:
        return None, {'mode': 'roi', 'roi_uv': roi.tolist(),
                      'selected_index': None, 'reason': 'roi_no_overlap'}
    matches.sort(key=lambda v: (-v[0], -int(v[1]), v[2]))
    overlap, center_inside, _, row, poly, bbox, center_px = matches[0]
    if overlap < min_roi_overlap:
        return None, {'mode': 'roi', 'roi_uv': roi.tolist(),
                      'selected_index': None, 'roi_overlap': overlap,
                      'reason': 'roi_overlap_below_threshold'}
    info = {'mode': 'roi', 'roi_uv': roi.tolist(),
            'selected_index': int(row['index']),
            'top_bbox_uv': bbox.tolist(),
            'top_polygon_uv': poly.tolist(),
            'top_center_inside_roi': center_inside,
            'roi_overlap': overlap,
            'reason': 'roi_overlap'}
    return row, info


def analyze_cloud(points: np.ndarray, *, plane_threshold: float = 0.006,
                  plane_iterations: int = 500, voxel: float = 0.012,
                  min_points: int = 20, min_height: float = 0.004,
                  max_height: float = 0.12, max_object_size: float = 0.12,
                  selection_min_height: float = 0.008,
                  select: str = 'best', index: int = 0,
                  seed: int = 42) -> dict:
    pts = np.asarray(points, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    plane = fit_plane_ransac(pts, threshold=plane_threshold,
                             iterations=plane_iterations, seed=seed)
    if plane is None:
        return {'schema': 'object-obb-v1', 'status': 'NO_PLANE',
                'point_count': int(len(pts)), 'clusters': [],
                'selected': None}
    heights = signed_heights(pts, plane)
    band = (heights >= min_height) & (heights <= max_height)
    band_pts = pts[band]
    clusters = voxel_clusters(band_pts, voxel=voxel, min_points=min_points)
    rows = []
    for i, cluster in enumerate(clusters):
        obb = fit_obb(cluster, plane)
        if obb is None:
            continue
        if obb.height_m > max_height or obb.height_m < selection_min_height:
            continue
        if max(obb.long_side_m, obb.short_side_m) > max_object_size:
            continue
        quality_flags = []
        if len(cluster) < 300:
            quality_flags.append('sparse_points_lt_300')
        if obb.short_side_m < 0.008:
            quality_flags.append('short_side_lt_8mm')
        if obb.top_point_fraction < 0.10:
            quality_flags.append('low_top_fraction')
        rows.append({
            'index': i,
            'point_count': int(len(cluster)),
            'centroid_xyz': [float(v) for v in cluster.mean(axis=0)],
            # Height is the strongest tabletop-object cue; sqrt(point support)
            # only breaks ties between tall candidates. A large flat table-texture
            # cluster must not outrank a tall sparse object patch.
            'object_score': float(obb.height_m * (1.0 + 0.05 * math.sqrt(len(cluster)))),
            'quality_flags': quality_flags,
            'obb': obb.to_dict(),
        })
    if not rows:
        return {'schema': 'object-obb-v1', 'status': 'NO_OBJECT',
                'point_count': int(len(pts)), 'plane': plane.to_dict(),
                'clusters': [], 'selected': None}
    if select == 'nearest':
        chosen = min(rows, key=lambda r: float(r['centroid_xyz'][2]))
    elif select == 'best':
        chosen = max(rows, key=lambda r: float(r['object_score']))
    elif select == 'index':
        matches = [r for r in rows if r['index'] == index]
        chosen = matches[0] if matches else None
    else:
        chosen = max(rows, key=lambda r: r['point_count'])
    if chosen is None:
        return {'schema': 'object-obb-v1', 'status': 'INDEX_NOT_FOUND',
                'point_count': int(len(pts)), 'plane': plane.to_dict(),
                'clusters': rows, 'selected': None}
    return {
        'schema': 'object-obb-v1',
        'status': 'OK',
        'point_count': int(len(pts)),
        'plane': plane.to_dict(),
        'height_band_m': [min_height, max_height],
        'selection_min_height_m': selection_min_height,
        'cluster_count': len(rows),
        'clusters': rows,
        'selected': chosen,
        'note': 'OBB is in cloud frame; not a robot pose or grasp authorization',
    }
