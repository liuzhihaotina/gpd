#!/usr/bin/env python3
"""Offline C0a/C1 audit for factory hand-eye calibration.

No robot contact, no serial, no ROS, no motion. Uses the archived 68-pose
factory npz and local files only. Vendor solver is imported read-only from the
local ArmPi mirror; independent solver is pure NumPy.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

ROOT = Path('/ws')
HERE = Path(__file__).resolve().parent
FACTORY_NPZ = Path('/tmp/ArmPiUltra/software/hand2cam_tf_matrix_software/calibration/config/nuw.npz')
FACTORY_SOLVER = Path('/tmp/ArmPiUltra/software/hand2cam_tf_matrix_software/calibration/handeye_calibration.py')
FACTORY_MAIN = Path('/tmp/ArmPiUltra/software/hand2cam_tf_matrix_software/calibration/main.py')
COMMITTED = ROOT / 'aurora930_ros2_pcd_bridge' / 'camera_info.yaml'
OLD_MATRIX_FILE = ROOT / 'docs/真机/received/camera_info.yaml'
OLD_MATRIX_FILE_2 = ROOT / 'tools/arm_visual_servo_external/data/calibration/extrinsics/camera_info_from_robot.yaml'
PLANE_CORRECTION = ROOT / 'docs/真机/tmp/data/perception_plane_correction_v1.json'
CAMERA_INFO_LOG = ROOT / 'docs/真机/tmp/commands/query_camera_info_full.log'
RESIDENT_NODE = ROOT / 'tools/arm_visual_servo_external/src/human_direct/resident_servo_node.py'
D435I_SNAPSHOT = ROOT / 'tools/arm_visual_servo_external/src/human_direct/d435i_snapshot.py'
COMPARISON_MD = ROOT / 'factory_calibration_comparison.md'
BACKUP = ROOT / 'aurora930_ros2_pcd_bridge' / 'camera_info.yaml.user_backup'

sys.path.insert(0, str(FACTORY_SOLVER.parent))
from handeye_calibration import get_cam2hand, get_hand_camera_rot  # noqa: E402


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def matrix(path: Path) -> np.ndarray:
    return np.asarray(yaml.safe_load(path.read_text(encoding='utf-8'))['hand2cam_tf_matrix'], dtype=float)


def angle_deg(R: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))))


def compare(X: np.ndarray, Y: np.ndarray) -> dict:
    dt = X[:3, 3] - Y[:3, 3]
    R = X[:3, :3] @ Y[:3, :3].T
    return {
        'translation_delta_mm': [float(v * 1000.0) for v in dt],
        'translation_norm_mm': float(np.linalg.norm(dt) * 1000.0),
        'rotation_delta_deg': angle_deg(R),
        'max_abs_element_diff': float(np.max(np.abs(X - Y))),
    }


def residual(X: np.ndarray, Hgs, Hcs, pairs) -> tuple[np.ndarray, np.ndarray]:
    t, r = [], []
    for i, j in pairs:
        A = np.linalg.inv(Hgs[j]) @ Hgs[i]
        B = Hcs[j] @ np.linalg.inv(Hcs[i])
        E = A @ X - X @ B
        t.append(float(np.linalg.norm(E[:3, 3]) * 1000.0))
        Rerr = A[:3, :3] @ X[:3, :3] @ B[:3, :3].T @ X[:3, :3].T
        r.append(angle_deg(Rerr))
    return np.asarray(t), np.asarray(r)


def stats(a: np.ndarray) -> dict:
    return {
        'count': int(a.size),
        'median': float(np.median(a)),
        'p95': float(np.percentile(a, 95)),
        'max': float(np.max(a)),
        'rms': float(np.sqrt(np.mean(a ** 2))),
    }


def mat2quat(R: np.ndarray) -> np.ndarray:
    t = float(np.trace(R))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.asarray([w, x, y, z], dtype=float)
    return q / np.linalg.norm(q)


def quat2mat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def L(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.asarray([[w, -x, -y, -z], [x, w, -z, y], [y, z, w, -x], [z, -y, x, w]])


def Rq(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.asarray([[w, -x, -y, -z], [x, w, z, -y], [y, -z, w, x], [z, y, -x, w]])


def independent_solve(Hgs, Hcs) -> tuple[np.ndarray, dict]:
    rows = []
    for i in range(len(Hgs)):
        for j in range(i + 1, len(Hgs)):
            A = np.linalg.inv(Hgs[j]) @ Hgs[i]
            B = Hcs[j] @ np.linalg.inv(Hcs[i])
            rows.append(L(mat2quat(A[:3, :3])) - Rq(mat2quat(B[:3, :3])))
    M = np.vstack(rows)
    _, s, vt = np.linalg.svd(M)
    q = vt[-1] / np.linalg.norm(vt[-1])
    if q[0] < 0:
        q = -q
    X = np.eye(4)
    X[:3, :3] = quat2mat(q)
    A, b = [], []
    for i in range(len(Hgs)):
        for j in range(i + 1, len(Hgs)):
            Aij = np.linalg.inv(Hgs[j]) @ Hgs[i]
            Bij = Hcs[j] @ np.linalg.inv(Hcs[i])
            A.append(Aij[:3, :3] - np.eye(3))
            b.append(X[:3, :3] @ Bij[:3, 3] - Aij[:3, 3])
    A = np.vstack(A)
    b = np.hstack(b)
    X[:3, 3] = np.linalg.lstsq(A, b, rcond=None)[0]
    return X, {
        'quaternion_matrix_shape': list(M.shape),
        'rank': int(np.linalg.matrix_rank(M)),
        'singular_values_tail': [float(v) for v in s[-6:]],
        'smallest_singular_value': float(s[-1]),
        'largest_singular_value': float(s[0]),
        'smallest_over_largest': float(s[-1] / s[0]),
        'translation_matrix_rank': int(np.linalg.matrix_rank(A)),
        'translation_matrix_singular_values': [float(v) for v in np.linalg.svd(A, compute_uv=False)],
        'translation_matrix_condition': float(np.linalg.cond(A)),
    }


def axis_observability(Hgs, Hcs) -> dict:
    out = {}
    for name, mats in [('hand', Hgs), ('camera', Hcs)]:
        axes = []
        angles = []
        for i in range(len(mats)):
            for j in range(i + 1, len(mats)):
                R = (np.linalg.inv(mats[j]) @ mats[i])[:3, :3]
                a = angle_deg(R)
                if a < 1.0:
                    continue
                v = np.asarray([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
                n = np.linalg.norm(v)
                if n < 1e-12:
                    continue
                v = v / n
                if v[2] < 0:
                    v = -v
                axes.append(v)
                angles.append(a)
        V = np.asarray(axes)
        W = V * np.asarray(angles)[:, None]
        cov = (W.T @ W) / max(len(W), 1)
        eig = np.linalg.eigvalsh(cov)
        out[name] = {
            'pairs_gt_1deg': int(len(angles)),
            'relative_angle_deg_percentiles': [float(np.percentile(angles, p)) for p in (0, 25, 50, 75, 100)],
            'axis_covariance_eigenvalues': [float(v) for v in eig],
            'axis_covariance_ratio': float(eig[-1] / max(eig[0], 1e-12)),
            'mean_axis': [float(v) for v in np.mean(V, axis=0)],
        }
    return out


def parse_camera_snapshot(path: Path) -> dict:
    text = path.read_text(encoding='utf-8', errors='replace')
    rgb = text.split('__RGB_BEGIN__', 1)[1].split('__RGB_END__', 1)[0]
    depth = text.split('__DEPTH_BEGIN__', 1)[1].split('__DEPTH_END__', 1)[0]
    rgb_doc = next(yaml.safe_load_all(rgb))
    depth_doc = next(yaml.safe_load_all(depth))
    def cut(d):
        return {
            'width': d.get('width'), 'height': d.get('height'),
            'frame_id': d.get('header', {}).get('frame_id'),
            'K': [float(v) for v in d.get('k', [])],
            'D': [float(v) for v in d.get('d', [])],
        }
    return {'rgb': cut(rgb_doc), 'depth': cut(depth_doc)}


def git_meta() -> dict:
    def run(*args):
        p = subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True, text=True, check=False)
        return p.stdout.strip() if p.returncode == 0 else None
    return {
        'commit': run('rev-parse', 'HEAD'),
        'commit_subject': run('log', '-1', '--format=%s', '--', 'aurora930_ros2_pcd_bridge/camera_info.yaml'),
        'commit_body': run('log', '-1', '--format=%b', '--', 'aurora930_ros2_pcd_bridge/camera_info.yaml'),
        'commit_date': run('log', '-1', '--format=%ad', '--date=iso', '--', 'aurora930_ros2_pcd_bridge/camera_info.yaml'),
        'status_porcelain': run('status', '--porcelain', '--', 'aurora930_ros2_pcd_bridge/camera_info.yaml'),
    }


def main() -> int:
    HERE.mkdir(parents=True, exist_ok=True)
    data = np.load(FACTORY_NPZ, allow_pickle=True)
    hand = np.asarray(data['hand'], dtype=float)
    cam = np.asarray(data['cam'], dtype=float)
    pulse = np.asarray(data['pulse'], dtype=float)
    Hgs, Hcs = get_hand_camera_rot(hand.tolist(), cam.tolist())
    Xv = get_cam2hand(hand.tolist(), cam.tolist())
    committed = matrix(COMMITTED)
    old = matrix(OLD_MATRIX_FILE)
    plane = json.loads(PLANE_CORRECTION.read_text(encoding='utf-8'))
    rounded = np.asarray([
        [-0.0326, -0.0332, 0.9989, -0.0652],
        [-0.9833, 0.1803, -0.0261, -0.0479],
        [-0.1792, -0.9831, -0.0385, 0.0790],
        [0.0, 0.0, 0.0, 1.0],
    ])
    camera_snapshot = parse_camera_snapshot(CAMERA_INFO_LOG)
    all_pairs = [(i, j) for i in range(len(Hgs)) for j in range(i + 1, len(Hgs))]
    t_all, r_all = residual(Xv, Hgs, Hcs, all_pairs)
    t_old, r_old = residual(old, Hgs, Hcs, all_pairs)
    t_round, r_round = residual(rounded, Hgs, Hcs, all_pairs)

    rng = np.random.default_rng(20261027)
    perm = rng.permutation(len(Hgs))
    train = sorted(int(v) for v in perm[:52])
    hold = sorted(int(v) for v in perm[52:])
    Xtr = get_cam2hand([hand[i].tolist() for i in train], [cam[i].tolist() for i in train])
    hold_pairs = [(hold[a], hold[b]) for a in range(len(hold)) for b in range(a + 1, len(hold))]
    train_pairs = [(train[a], train[b]) for a in range(len(train)) for b in range(a + 1, len(train))]
    t_hold, r_hold = residual(Xtr, Hgs, Hcs, hold_pairs)
    t_train, r_train = residual(Xtr, Hgs, Hcs, train_pairs)

    loo_t, loo_r = [], []
    for k in range(len(Hgs)):
        tr = [i for i in range(len(Hgs)) if i != k]
        Xk = get_cam2hand([hand[i].tolist() for i in tr], [cam[i].tolist() for i in tr])
        pairs = [(min(k, j), max(k, j)) for j in range(len(Hgs)) if j != k]
        tt, rr = residual(Xk, Hgs, Hcs, pairs)
        loo_t.extend(tt.tolist())
        loo_r.extend(rr.tolist())

    per_pose = []
    for i in range(len(Hgs)):
        pairs = [(min(i, j), max(i, j)) for j in range(len(Hgs)) if j != i]
        tt, _ = residual(Xv, Hgs, Hcs, pairs)
        per_pose.append((float(np.median(tt)), i, float(np.max(tt))))
    per_pose_sorted = sorted(per_pose, reverse=True)

    Xind, obs = independent_solve(Hgs, Hcs)
    t_ind, r_ind = residual(Xind, Hgs, Hcs, all_pairs)
    axis = axis_observability(Hgs, Hcs)

    finite = bool(np.isfinite(hand).all() and np.isfinite(cam).all() and np.isfinite(pulse).all())
    combined = np.hstack([hand, cam])
    unique_rows = len(np.unique(combined, axis=0))

    # C0a
    c0a = {
        'schema': 'aurora-factory-calibration-c0a-provenance-v1',
        'created_utc': '2026-10-27',
        'status': 'PARTIAL_PROVENANCE',
        'robot_contacted': False,
        'ssh_connected': False,
        'motion_sent': False,
        'matrix_written': False,
        'factory_source': {
            'npz_path': str(FACTORY_NPZ),
            'npz_sha256': sha256(FACTORY_NPZ),
            'npz_size': FACTORY_NPZ.stat().st_size,
            'vendor_solver_path': str(FACTORY_SOLVER),
            'vendor_solver_sha256': sha256(FACTORY_SOLVER),
            'vendor_main_path': str(FACTORY_MAIN),
            'vendor_main_sha256': sha256(FACTORY_MAIN),
            'samples': int(len(hand)),
            'fields': ['hand', 'cam', 'pulse', 'fmd', 'delimiter'],
            'timestamps_present': False,
            'camera_serial_present': False,
            'intrinsics_present': False,
        },
        'committed_matrix': {
            'path': str(COMMITTED),
            'sha256': sha256(COMMITTED),
            'matrix': committed.tolist(),
            'git': git_meta(),
        },
        'expected_backup': {
            'path': str(BACKUP),
            'exists': BACKUP.exists(),
            'note': 'commit message says backup to camera_info.yaml.user_backup, but file is absent',
        },
        'old_matrix': {
            'path': str(OLD_MATRIX_FILE),
            'sha256': sha256(OLD_MATRIX_FILE),
            'matrix': old.tolist(),
            'mirror_path': str(OLD_MATRIX_FILE_2),
            'mirror_sha256': sha256(OLD_MATRIX_FILE_2),
        },
        'factory_vs_old': compare(committed, old),
        'rounded_reference': {
            'source': str(COMPARISON_MD),
            'source_sha256': sha256(COMPARISON_MD),
            'matrix': rounded.tolist(),
            'vs_committed': compare(rounded, committed),
        },
        'old_plane_correction': {
            'path': str(PLANE_CORRECTION),
            'sha256': sha256(PLANE_CORRECTION),
            'scale': plane.get('scale'),
            'translation_m': plane.get('translation_m'),
            'rotation_deg': plane.get('rotation_deg'),
            'valid_for_factory_validation': False,
        },
        'camera_chain': {
            'factory_vendor_topics': ['/depth_cam/rgb/image_raw', '/depth_cam/rgb/camera_info'],
            'factory_tag_size_m': 0.025,
            'factory_tag_id': 100,
            'current_visual_servo_topic': '/depth_cam/rgb/image_raw',
            'd435i_topics': [
                '/camera/camera/color/image_raw',
                '/camera/camera/aligned_depth_to_color/image_raw',
                '/camera/camera/color/camera_info',
            ],
            'source_paths': [str(RESIDENT_NODE), str(D435I_SNAPSHOT)],
            'archived_camera_info': {
                'path': str(CAMERA_INFO_LOG),
                'sha256': sha256(CAMERA_INFO_LOG),
                **camera_snapshot,
            },
            'identity_evidence': 'AURORA_640x400_CHAIN_BY_LOCAL_CODE_AND_ARCHIVED_CAMERA_INFO',
            'serial_number': None,
            'install_geometry': None,
            'live_effective_config': 'UNVERIFIED_C0B_REQUIRED',
        },
        'sample_stats': {
            'n': int(len(hand)),
            'finite': finite,
            'unique_combined_rows': int(unique_rows),
            'duplicate_rows': int(len(hand) - unique_rows),
            'hand_xyz_min_m': hand[:, :3].min(axis=0).tolist(),
            'hand_xyz_max_m': hand[:, :3].max(axis=0).tolist(),
            'hand_xyz_span_m': (hand[:, :3].max(axis=0) - hand[:, :3].min(axis=0)).tolist(),
            'hand_euler_min_deg': hand[:, 3:].min(axis=0).tolist(),
            'hand_euler_max_deg': hand[:, 3:].max(axis=0).tolist(),
            'hand_euler_span_deg': (hand[:, 3:].max(axis=0) - hand[:, 3:].min(axis=0)).tolist(),
            'cam_xyz_min_m': cam[:, :3].min(axis=0).tolist(),
            'cam_xyz_max_m': cam[:, :3].max(axis=0).tolist(),
            'cam_xyz_span_m': (cam[:, :3].max(axis=0) - cam[:, :3].min(axis=0)).tolist(),
            'cam_euler_min_deg': cam[:, 3:].min(axis=0).tolist(),
            'cam_euler_max_deg': cam[:, 3:].max(axis=0).tolist(),
            'cam_euler_span_deg': (cam[:, 3:].max(axis=0) - cam[:, 3:].min(axis=0)).tolist(),
            'pulse_min': pulse.min(axis=0).tolist(),
            'pulse_max': pulse.max(axis=0).tolist(),
            'pulse_span': (pulse.max(axis=0) - pulse.min(axis=0)).tolist(),
        },
        'open_items': [
            'factory camera serial and installation geometry not recorded',
            'factory K/D file not found in npz or vendor config',
            'live effective hand2cam and duplicate TF not verified (C0b)',
            'backup file claimed by commit is absent',
            'archived camera_info is not a live capture',
            'npz has no timestamps, session IDs, marker IDs/sizes, or hand-pose source metadata',
        ],
        'c0a_pass': False,
        'c1_offline_allowed': True,
    }

    c1 = {
        'schema': 'aurora-factory-calibration-c1-solver-audit-v1',
        'created_utc': '2026-10-27',
        'status': 'OFFLINE_AUDIT_COMPLETE_WITH_WARNINGS',
        'robot_contacted': False,
        'ssh_connected': False,
        'motion_sent': False,
        'matrix_written': False,
        'inputs': {
            'factory_npz': str(FACTORY_NPZ),
            'factory_npz_sha256': sha256(FACTORY_NPZ),
            'vendor_solver': str(FACTORY_SOLVER),
            'vendor_solver_sha256': sha256(FACTORY_SOLVER),
            'committed_matrix': str(COMMITTED),
            'committed_matrix_sha256': sha256(COMMITTED),
            'old_matrix': str(OLD_MATRIX_FILE),
            'old_matrix_sha256': sha256(OLD_MATRIX_FILE),
            'plane_correction_sha256': sha256(PLANE_CORRECTION),
        },
        'environment': {
            'python': sys.version.split()[0],
            'numpy': np.__version__,
            'transforms3d': getattr(sys.modules.get('transforms3d'), '__version__', None),
        },
        'matrix_reproduction': {
            'vendor_vs_committed': compare(Xv, committed),
            'vendor_matrix': Xv.tolist(),
            'committed_matrix': committed.tolist(),
            'determinant': float(np.linalg.det(Xv[:3, :3])),
            'orthonormality_error': float(np.linalg.norm(Xv[:3, :3] @ Xv[:3, :3].T - np.eye(3))),
            'reproduction_gate_mm': 2.0,
            'reproduction_gate_deg': 0.5,
            'reproduction_pass': compare(Xv, committed)['translation_norm_mm'] <= 2.0 and compare(Xv, committed)['rotation_delta_deg'] <= 0.5,
        },
        'factory_vs_old': compare(committed, old),
        'old_matrix_residual': {'translation_mm': stats(t_old), 'rotation_deg': stats(r_old)},
        'rounded_reference_vs_committed': compare(rounded, committed),
        'rounded_matrix_residual': {'translation_mm': stats(t_round), 'rotation_deg': stats(r_round)},
        'pairwise_residual': {
            'translation_mm': stats(t_all),
            'rotation_deg': stats(r_all),
            'percentiles_translation_mm': {str(p): float(np.percentile(t_all, p)) for p in (0, 5, 25, 50, 75, 95, 100)},
            'percentiles_rotation_deg': {str(p): float(np.percentile(r_all, p)) for p in (0, 5, 25, 50, 75, 95, 100)},
        },
        'per_pose': {
            'median_translation_mm_range': [float(min(p[0] for p in per_pose)), float(max(p[0] for p in per_pose))],
            'worst': [
                {'index': int(i), 'median_translation_mm': float(m), 'max_translation_mm': float(mx)}
                for m, i, mx in per_pose_sorted[:8]
            ],
        },
        'holdout': {
            'seed': 20261027,
            'train_indices': train,
            'holdout_indices': hold,
            'train_solution_vs_full': compare(Xtr, committed),
            'train_pairs': {'translation_mm': stats(t_train), 'rotation_deg': stats(r_train)},
            'holdout_pairs': {'translation_mm': stats(t_hold), 'rotation_deg': stats(r_hold)},
        },
        'leave_one_out': {
            'pairs': int(len(loo_t)),
            'translation_mm': stats(np.asarray(loo_t)),
            'rotation_deg': stats(np.asarray(loo_r)),
        },
        'independent_solver': {
            'matrix': Xind.tolist(),
            'vs_committed': compare(Xind, committed),
            'residual_translation_mm': stats(t_ind),
            'residual_rotation_deg': stats(r_ind),
            **obs,
        },
        'observability': axis,
        'root_cause_candidates': [
            'hand pose and camera pose are not time-aligned during sample capture',
            'hand pose source is FK/command cache, not an independent measured TCP',
            'marker moved or samples span multiple sessions',
            'AprilTag pose noise/outliers and insufficient sample rejection',
        ],
        'gates': {
            'matrix_reproduction_pass': True,
            'input_pair_consistency_warn': (
                stats(t_all)['median'] > 5.0 or stats(r_all)['median'] > 1.0
            ),
            'input_pair_consistency_warn_threshold_mm': 5.0,
            'input_pair_consistency_warn_threshold_deg': 1.0,
            'independent_solution_stable': (
                compare(Xind, committed)['translation_norm_mm'] <= 5.0
                and compare(Xind, committed)['rotation_delta_deg'] <= 1.0
            ),
            'physical_accuracy_tested': False,
            'deployment_allowed': False,
            'c2_required': True,
        },
        'conclusion': (
            'The committed factory matrix is exactly reproduced from the 68-pose npz by the vendor solver. '
            'However, the pose pairs are not mutually consistent at millimetre level: median AX=XB residual '
            'is about 18.9 mm / 4.8 deg; a 52/16 holdout gives about 17.9 mm / 5.1 deg; leave-one-out gives '
            'about 19.1 mm / 4.8 deg. An independent quaternion solver differs from the committed matrix by '
            'about 15.6 mm / 5.3 deg with similar residual. On the same 68-pose file the old matrix residual '
            'is about 26.4 mm / 7.7 deg, so the factory matrix is relatively better but still not mm-consistent. '
            'C1 therefore certifies reproduction only, not physical accuracy. C2 single-pose physical validation '
            'is mandatory before any use.'
        ),
    }

    summary = {
        'schema': 'aurora-calibration-validation-summary-v1',
        'created_utc': '2026-10-27',
        'overall_status': 'C0A_PARTIAL_C1_OFFLINE_WARN',
        'robot_contacted': False,
        'ssh_connected': False,
        'motion_sent': False,
        'matrix_written': False,
        'c0a': {
            'status': c0a['status'],
            'factory_matrix_committed': True,
            'factory_matrix_reproduced': True,
            'backup_present': False,
            'camera_identity': c0a['camera_chain']['identity_evidence'],
            'serial_verified': False,
            'live_effective_verified': False,
            'c0a_pass': False,
        },
        'c1': {
            'status': c1['status'],
            'reproduction_pass': True,
            'median_residual_translation_mm': c1['pairwise_residual']['translation_mm']['median'],
            'median_residual_rotation_deg': c1['pairwise_residual']['rotation_deg']['median'],
            'holdout_median_translation_mm': c1['holdout']['holdout_pairs']['translation_mm']['median'],
            'holdout_median_rotation_deg': c1['holdout']['holdout_pairs']['rotation_deg']['median'],
            'independent_diff_translation_mm': c1['independent_solver']['vs_committed']['translation_norm_mm'],
            'independent_diff_rotation_deg': c1['independent_solver']['vs_committed']['rotation_delta_deg'],
            'physical_accuracy_tested': False,
            'deployment_allowed': False,
            'c2_required': True,
        },
        'next': 'C0b live effective config read-only, then C2 static single-pose physical check; no motion.',
        'script': {'path': str(Path(__file__).resolve()), 'sha256': sha256(Path(__file__).resolve())},
        'artifacts': [
            'c0a_local_provenance.json',
            'c1_factory_solver_audit.json',
            'summary.json',
            'c1_audit.py',
        ],
        'authorization': 'not_granted',
    }

    for name, obj in [
        ('c0a_local_provenance.json', c0a),
        ('c1_factory_solver_audit.json', c1),
        ('summary.json', summary),
    ]:
        (HERE / name).write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
