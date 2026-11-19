#!/usr/bin/env python3
"""Pure NumPy diagnostic geometry for a red cube. No ROS, IK or motion.

Use actual 3D axes, and estimate two top-face edges in the support plane.
Rectangle output is a hypothesis: incomplete depth can still look rectangular.
It is deliberately not an executable grasp or a calibrated physical gripper axis.
"""
from __future__ import annotations

import math
import numpy as np


def axial_mean(vectors):
    """Sign-invariant mean of 3D unit axes, preserving the out-of-image component."""
    vectors = np.asarray(vectors, dtype=float)
    if (vectors.ndim != 2 or vectors.shape[1] != 3 or len(vectors) == 0
            or not np.isfinite(vectors).all()):
        raise ValueError('expected finite nonempty Nx3 axes')
    lengths = np.linalg.norm(vectors, axis=1)
    if np.any(lengths < 1e-10):
        raise ValueError('zero axis')
    unit = vectors / lengths[:, None]
    values, basis = np.linalg.eigh(unit.T @ unit / len(unit))
    if values[-1] - values[-2] < 0.05:
        raise ValueError('ambiguous 3D axial mean')
    axis = basis[:, -1]
    if axis @ unit[0] < 0:
        axis = -axis
    return axis


def diagnostic_axis(pose, samples):
    """Never lift a camera XY angle to 3D by setting its Z component to zero."""
    if 'axis_camera' in pose:
        return axial_mean([pose['axis_camera']]), 'pose.axis_camera'
    accepted = [s for s in samples if s.get('frame_accepted') is True]
    if accepted and all('axis' in s for s in accepted):
        return axial_mean([s['axis'] for s in accepted]), 'accepted_samples.axis'
    return None, 'missing_3d_axis; camera_XY_angle_not_lifted_to_3D'


def transform_top_edges(diagnostics, camera_to_base, *, min_frames=5):
    """Transform depth-supported edge pairs to base; never fabricate XY axes.

    Keep actual 3D orthogonal vectors even when their XY projections cease to
    be orthogonal because the camera-to-base/support geometry is inconsistent.
    """
    transform = np.asarray(camera_to_base, float)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[:3,:3].T@transform[:3,:3],np.eye(3),atol=1e-6)
            or not np.isclose(np.linalg.det(transform[:3,:3]),1,atol=1e-6)):
        raise ValueError('expected proper rigid camera transform')
    groups = []
    for row in diagnostics:
        if row.get('geometry_checks_passed') is not True:
            continue
        edges = np.asarray(row['edge_vectors_camera'],float)
        if (edges.shape != (2,3) or not np.isfinite(edges).all()
                or not np.allclose(edges@edges.T,np.eye(2),atol=1e-5)):
            raise ValueError('invalid top edge pair')
        groups.append(edges @ transform[:3,:3].T)
    result = {'schema':'red-cube-base-edge-diagnostic-v1','valid_frames':len(groups),
              'edge_vectors_base':None,'edge_groups_base_xy_deg_mod180':None,
              'execution_allowed':False,'servo_command_sent':False,
              'physical_gripper_axis_verified':False,
              'unseen_top_boundaries_verified':False}
    if len(groups) < min_frames:
        result['rejection_reasons']=['too_few_supported_top_edge_frames']
        return result
    reference = groups[0]
    aligned = []
    for pair in groups:
        if abs(pair[1]@reference[0]) > abs(pair[0]@reference[0]):
            pair = pair[::-1]
        aligned.append(pair)
    axes = np.array([axial_mean([pair[k] for pair in aligned]) for k in (0,1)])
    mad = []
    for k,axis in enumerate(axes):
        degrees = np.degrees(np.arccos(np.clip(np.abs(np.array([p[k] for p in aligned])@axis),0,1)))
        mad.append(float(np.median(degrees)))
    reasons=[]
    if max(mad) > 3:
        reasons.append('top_edge_temporal_spread_exceeds_3deg')
    xy = np.linalg.norm(axes[:,:2],axis=1)
    if min(xy) < 1e-8:
        reasons.append('edge_nearly_vertical_in_base')
        angles=None
    else:
        angles=(np.degrees(np.arctan2(axes[:,1],axes[:,0]))%180).tolist()
        if abs(abs((angles[0]-angles[1]+90)%180-90)-90) > 5:
            reasons.append('projected_edges_not_orthogonal_within_5deg_check_camera_chain')
    result.update(edge_vectors_base=axes.tolist(),edge_groups_base_xy_deg_mod180=angles,
                  temporal_axial_median_deviation_deg=mad,rejection_reasons=reasons,
                  geometry_checks_passed=not reasons)
    return result


def plane_basis(normal):
    normal = np.asarray(normal, float)
    if normal.shape != (3,) or not np.isfinite(normal).all():
        raise ValueError('invalid normal')
    norm = np.linalg.norm(normal)
    if norm < 1e-10:
        raise ValueError('zero normal')
    normal = normal / norm
    reference = np.eye(3)[np.argmin(np.abs(normal))]
    u = np.cross(normal, reference)
    u /= np.linalg.norm(u)
    return np.column_stack((u, np.cross(normal, u)))


def convex_hull(points):
    points = sorted(set(map(tuple, np.asarray(points, float))))
    if len(points) < 3:
        raise ValueError('too few unique plane points')
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = np.array(lower[:-1]+upper[:-1])
    if len(hull) < 3:
        raise ValueError('collinear plane points')
    return hull


def top_rectangle(points, normal, *, expected_side_m=None):
    """Minimum-area enclosing rectangle of depth-supported top points.

    Points must already be restricted to the red object and top-height band.
    Robustness checks report evidence, never certify unseen boundaries. If
    supplied, side length is a check only; it never expands the observed box.
    """
    points = np.asarray(points, float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 100
            or not np.isfinite(points).all()):
        raise ValueError('expected at least 100 finite top points')
    if expected_side_m is not None and (not math.isfinite(expected_side_m)
                                        or expected_side_m <= 0):
        raise ValueError('invalid reference side length')
    basis = plane_basis(normal)
    normal = np.cross(basis[:, 0], basis[:, 1])
    origin = np.mean(points, axis=0)
    uv = (points-origin) @ basis
    hull = convex_hull(uv)
    candidates = []
    for edge in np.roll(hull, -1, axis=0)-hull:
        u = edge/np.linalg.norm(edge)
        rotation = np.column_stack((u, [-u[1], u[0]]))
        projections = hull @ rotation
        low, high = projections.min(axis=0), projections.max(axis=0)
        candidates.append((float(np.prod(high-low)), rotation, low, high))
    _, rotation, low, high = min(candidates, key=lambda c: c[0])
    sizes = high-low
    if sizes.min() < .003:
        raise ValueError('degenerate top footprint')
    center_uv = rotation @ ((low+high)/2)
    corners_local = np.array([[low[0],low[1]], [high[0],low[1]],
                              [high[0],high[1]], [low[0],high[1]]])
    corners = origin + (corners_local @ rotation.T) @ basis.T
    axes = basis @ rotation
    projected = uv @ rotation
    normalized = (projected-low)/sizes
    # Require evidence on central portions of all four borders; do not let
    # corner-only points supply an entire missing edge.
    counts = []
    for k in (0, 1):
        along = normalized[:, 1-k]
        middle = (along >= .2) & (along <= .8)
        for end in (0., 1.):
            counts.append(int(np.count_nonzero(middle & (abs(normalized[:, k]-end) <= .08))))
    hull_area = .5*abs(np.dot(hull[:,0], np.roll(hull[:,1], -1))
                       - np.dot(hull[:,1], np.roll(hull[:,0], -1)))
    fill = float(hull_area / np.prod(sizes))
    reasons = []
    if fill < .85:
        reasons.append('footprint_not_rectangular')
    if min(counts) < 5:
        reasons.append('insufficient_evidence_on_all_four_edges')
    residual = (points-origin) @ normal
    rms = float(np.sqrt(np.mean(residual**2)))
    if rms > .002:
        reasons.append('top_not_parallel_to_support_within_2mm_rms')
    if expected_side_m is not None and np.any(abs(sizes-expected_side_m) > .2*expected_side_m):
        reasons.append('observed_sides_disagree_with_reference_by_over_20pct')
    return {'schema':'red-cube-top-rectangle-diagnostic-v1',
            'center_top_camera_m':(origin+basis@center_uv).tolist(),
            'corners_top_camera_m':corners.tolist(),
            'edge_vectors_camera':axes.T.tolist(), 'observed_sides_m':sizes.tolist(),
            'top_parallel_plane_rms_m':rms, 'hull_rectangle_area_ratio':fill,
            'central_edge_support_counts':counts,
            'geometry_checks_passed':not reasons, 'rejection_reasons':reasons,
            'expected_side_check_m':expected_side_m,
            'unseen_boundaries_verified':False, 'execution_allowed':False,
            'servo_command_sent':False,
            'limitations':['rectangle uses visible depth-supported top points only',
                           'passing checks does not establish complete top-face coverage',
                           'physical gripper axis calibration is still required']}
