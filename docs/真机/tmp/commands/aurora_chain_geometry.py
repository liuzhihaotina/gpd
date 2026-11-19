#!/usr/bin/env python3
"""Pure diagnostic of observed support plane versus SDK base vertical.

This is not a calibration solver. An inconsistency cannot identify whether
extrinsic, joint zeros, mounting, table tilt or depth bias caused it.
"""
from __future__ import annotations
import math
import numpy as np


def support_chain_diagnostic(samples, camera_to_base, *, diagnostic_limit_deg=5.):
    T=np.asarray(camera_to_base,float)
    if (T.shape!=(4,4) or not np.isfinite(T).all()
            or not np.allclose(T[3],[0,0,0,1],atol=1e-8)
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-6)
            or not np.isclose(np.linalg.det(T[:3,:3]),1.,atol=1e-6)):
        raise ValueError('expected proper camera-to-base transform')
    if not math.isfinite(diagnostic_limit_deg) or not 0<diagnostic_limit_deg<90:
        raise ValueError('invalid diagnostic angular limit')
    rows=[]
    for sample in samples:
        if sample.get('frame_accepted') is not True or 'table_normal' not in sample:
            continue
        n=np.asarray(sample['table_normal'],float)
        if n.shape!=(3,) or not np.isfinite(n).all() or np.linalg.norm(n)<1e-10:
            raise ValueError('invalid observed support normal')
        length=float(np.linalg.norm(n));nb=T[:3,:3]@(n/length)
        tilt=math.degrees(math.acos(float(np.clip(abs(nb[2]),0,1))))
        row={'index':sample.get('index'),'normal_base':nb.tolist(),
             'tilt_from_base_vertical_deg':tilt}
        # Plane normal transforms with R and d_base=d_cam-n_base dot t.
        # Normalize d together with n; never assume positive/negative normal.
        if 'table_plane_d' in sample:
            d=float(sample['table_plane_d'])/length
            if not math.isfinite(d):raise ValueError('nonfinite plane offset')
            row['support_plane_base_d_m']=d-float(nb@T[:3,3])
        rows.append(row)
    median=float(np.median([r['tilt_from_base_vertical_deg'] for r in rows])) if rows else None
    return {'schema':'support-camera-base-consistency-v1','observations':rows,
        'median_tilt_from_base_vertical_deg':median,
        'diagnostic_limit_deg':diagnostic_limit_deg,
        'support_consistent_with_base_horizontal':median<=diagnostic_limit_deg if median is not None else None,
        'absolute_3d_geometry_validated':False,
        'physical_table_horizontal_verified':False,
        'calibration_cause_identified':False,
        'scope':'comparison against base-horizontal hypothesis, not a table-level measurement or calibration fit',
        'execution_allowed':False,'servo_command_sent':False}
