"""Pixel <-> ray <-> table-plane geometry for a wrist-mounted RGB camera.

Purpose: get a metric target from a *monocular* pixel without any point cloud.

The chain is the classic one::

    pixel (u, v)
      -> ray in camera frame             (pinhole, intrinsics only)
      -> ray in base frame               (T_base_cam = T_base_tool @ T_tool_cam)
      -> intersect plane z = h           (h = known block top height)
      -> target XY in base frame

Why this is allowed to work while the hand-eye is "5 cm off": the *very last*
millimetres are not taken from this number. It only has to land inside the
visual-servo capture basin, and the servo closes the rest in image space.
Absolute translation error mostly shifts the plane origin, not the ray
direction; direction error is what the servo cannot see, so it is the one that
matters and the one measured in ``tests/test_geometry.py``.

No ROS, no hardware, no calibration files read at import time.
"""
from __future__ import annotations

import math

import numpy as np


def intrinsics(fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)


def rotation_z(deg: float) -> np.ndarray:
    r = math.radians(deg)
    return np.array([[math.cos(r), -math.sin(r), 0.0],
                     [math.sin(r), math.cos(r), 0.0],
                     [0.0, 0.0, 1.0]])


def compose(*transforms: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    for t in transforms:
        if np.asarray(t).shape != (4, 4):
            raise ValueError('each transform must be 4x4')
        out = out @ np.asarray(t, dtype=float)
    return out


def invert(transform: np.ndarray) -> np.ndarray:
    transform = np.asarray(transform, dtype=float)
    if transform.shape != (4, 4):
        raise ValueError('transform must be 4x4')
    r = transform[:3, :3]
    t = transform[:3, 3]
    out = np.eye(4)
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t
    return out


def pixel_to_ray(u: float, v: float, k: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Camera-frame ray: origin at the optical centre, unit direction."""
    fx, fy = float(k[0, 0]), float(k[1, 1])
    cx, cy = float(k[0, 2]), float(k[1, 2])
    if fx == 0.0 or fy == 0.0:
        raise ValueError('intrinsics need nonzero focal length')
    direction = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return np.zeros(3), direction / np.linalg.norm(direction)


def project(point_cam, k: np.ndarray) -> tuple[float, float]:
    p = np.asarray(point_cam, dtype=float)
    if p.shape != (3,):
        raise ValueError('point must be 3-vector')
    if p[2] == 0.0:
        raise ValueError('point on the image plane')
    fx, fy = float(k[0, 0]), float(k[1, 1])
    cx, cy = float(k[0, 2]), float(k[1, 2])
    return fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy


def point_at_height(transform_base_cam: np.ndarray, u: float, v: float,
                    k: np.ndarray, z: float) -> np.ndarray:
    """Intersect the pixel ray with the horizontal plane ``z = constant``.

    Raises ``ValueError`` when the ray is (near) parallel to the plane: a
    grazing view must fail loudly instead of returning a point kilometres away.
    """
    t = np.asarray(transform_base_cam, dtype=float)
    if t.shape != (4, 4):
        raise ValueError('transform must be 4x4')
    origin_cam, dir_cam = pixel_to_ray(u, v, k)
    r = t[:3, :3]
    origin = r @ origin_cam + t[:3, 3]
    direction = r @ dir_cam
    norm = float(np.linalg.norm(direction))
    if norm == 0.0:
        raise ValueError('degenerate ray')
    direction = direction / norm
    if abs(float(direction[2])) < 1e-3:
        raise ValueError('ray nearly parallel to the target plane')
    s = (float(z) - float(origin[2])) / float(direction[2])
    if s <= 0.0:
        raise ValueError('target plane is behind the camera')
    return origin + s * direction


def pixel_scale_px_per_m(transform_base_cam: np.ndarray, u: float, v: float,
                         k: np.ndarray, z: float) -> float:
    """Local image scale near a pixel: how many pixels per metre on the plane.

    Used to turn a pixel tolerance into a metric tolerance without trusting
    absolute calibration: this is a *derivative*, so the hand-eye translation
    cancels and only the ray direction matters.
    """
    p0 = point_at_height(transform_base_cam, u, v, k, z)
    p1 = point_at_height(transform_base_cam, u + 1.0, v, k, z)
    p2 = point_at_height(transform_base_cam, u, v + 1.0, k, z)
    du = float(np.linalg.norm(p1 - p0))
    dv = float(np.linalg.norm(p2 - p0))
    if du == 0.0 or dv == 0.0:
        raise ValueError('degenerate scale')
    return 1.0 / math.sqrt(du * dv)


def look_down_transform(height_m: float, yaw_deg: float = 0.0,
                        xy=(0.0, 0.0)) -> np.ndarray:
    """Convenience: camera above a table, optical axis pointing down (-Z base).

    Camera frame convention: +Z forward along the optical axis, +X right,
    +Y down (same as the pinhole model above).
    """
    t = np.eye(4)
    # rotating camera +Z onto base -Z, keeping a right-handed frame
    t[:3, :3] = rotation_z(yaw_deg) @ np.array([[1.0, 0.0, 0.0],
                                                [0.0, -1.0, 0.0],
                                                [0.0, 0.0, -1.0]])
    t[:3, 3] = np.array([float(xy[0]), float(xy[1]), float(height_m)])
    return t
