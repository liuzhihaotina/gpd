#!/usr/bin/env python3
"""手眼标定求解器 (eye-in-hand, Tsai AX=XB)

输入：hand_eye_calib_collect.py 采集的 calibration_data.yaml
输出：新的 hand2cam_tf_matrix，替换 camera_info.yaml 中的旧值

原理：
  eye-in-hand 变换链：
    T_base_marker = T_base_end @ T_end_cam @ T_cam_marker
  固定同一个标定板，两个不同手臂姿态 A、B：
    T_A_base_marker = T_B_base_marker（标定板不动）
    => T_A_base_end @ X @ T_A_cam_marker = T_B_base_end @ X @ T_B_cam_marker
    => (T_B_base_end^-1 @ T_A_base_end) @ X = X @ (T_B_cam_marker @ T_A_cam_marker^-1)
    令 A_i = T_i_base_end^-1 @ T_{i+1}_base_end，B_i = T_{i+1}_cam_marker @ T_i_cam_marker^-1
    则 A_i @ X = X @ B_i  => 经典 AX=XB 问题

依赖：numpy, scipy, opencv-python, pyyaml
"""
import sys
import math
import yaml
import numpy as np
from scipy.spatial.transform import Rotation


def quat_to_matrix(qw, qx, qy, qz, tx, ty, tz):
    """quaternion + translation -> 4x4 SE3"""
    R = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()  # scipy 用 [x,y,z,w]
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [tx, ty, tz]
    return T


def rvec_tvec_to_matrix(rvec, tvec):
    """rvec/tvec (OpenCV) -> 4x4 SE3"""
    R, _ = __import__('cv2').Rodrigues(np.array(rvec, dtype=float))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array(tvec, dtype=float)
    return T


def matrix_to_log(T):
    """SE3 -> (rotation_log_vec, translation) for linear AX=XB"""
    R = T[:3, :3]
    t = T[:3, 3]
    theta = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2.0)))
    if abs(theta) < 1e-9:
        return np.zeros(3), t
    log_R = theta / (2 * math.sin(theta)) * np.array([
        R[2, 1] - R[1, 2],
        R[0, 2] - R[2, 0],
        R[1, 0] - R[0, 1]
    ])
    return log_R, t


def skew(v):
    return np.array([[0, -v[2], v[1]],
                     [v[2], 0, -v[0]],
                     [-v[1], v[0], 0]])


def solve_hand_eye_tsai(A_list, B_list):
    """
    Tsai/Lenz AX=XB solver.
    A_list: list of T_A_i (relative end-effector motions, base frame)
    B_list: list of T_B_i (relative marker motions, camera frame)
    Returns X (4x4): T_end_cam (end-effector -> camera, i.e. hand2cam)
    """
    n = len(A_list)
    assert n >= 3, "需要至少 3 对运动"

    # Step 1: solve rotation
    M = np.zeros((3 * n, 3))
    b_vec = np.zeros(3 * n)
    for i, (A, B) in enumerate(zip(A_list, B_list)):
        Ra, ta = A[:3, :3], A[:3, 3]
        Rb, tb = B[:3, :3], B[:3, 3]

        log_a, _ = matrix_to_log(A)
        log_b, _ = matrix_to_log(B)

        # Tsai: (Ra + I) * Pcg = Pb - Pa
        Pa = log_a / np.linalg.norm(log_a)
        Pb = log_b / np.linalg.norm(log_b)

        M[3*i:3*i+3] = skew(Pa + Pb)
        b_vec[3*i:3*i+3] = Pb - Pa

    # Least-squares solve
    x_prime, _, _, _ = np.linalg.lstsq(M, b_vec, rcond=None)
    theta = 2 * math.atan(np.linalg.norm(x_prime))
    x_unit = x_prime / (np.linalg.norm(x_prime) + 1e-12)
    
    # Rodrigues formula
    R_x = (math.cos(theta) * np.eye(3) +
           (1 - math.cos(theta)) * np.outer(x_unit, x_unit) +
           math.sin(theta) * skew(x_unit))

    # Step 2: solve translation
    C = np.zeros((3 * n, 3))
    d = np.zeros(3 * n)
    for i, (A, B) in enumerate(zip(A_list, B_list)):
        Ra, ta = A[:3, :3], A[:3, 3]
        Rb, tb = B[:3, :3], B[:3, 3]
        C[3*i:3*i+3] = Ra - np.eye(3)
        d[3*i:3*i+3] = R_x @ tb - ta

    t_x, _, _, _ = np.linalg.lstsq(C, d, rcond=None)

    X = np.eye(4)
    X[:3, :3] = R_x
    X[:3, 3] = t_x
    return X


def reprojection_error(X, T_ends, T_markers):
    """计算重投影误差：每对 (T_end, T_marker) 下预测标定板在base系的位置一致性"""
    positions = []
    for T_end, T_marker in zip(T_ends, T_markers):
        T_base_marker = T_end @ X @ T_marker
        positions.append(T_base_marker[:3, 3])
    positions = np.array(positions)
    errors = np.linalg.norm(positions - positions.mean(axis=0), axis=1)
    return errors.mean(), errors.max(), positions.mean(axis=0)


def solve(data_path, output_yaml, current_yaml):
    with open(data_path) as f:
        data = yaml.safe_load(f)

    samples = data['samples']
    n = len(samples)
    print(f"加载 {n} 组标定数据")
    if n < 5:
        print(f"警告：只有 {n} 组，建议至少 5 组")

    # 解析每组：T_end（末端在base系）和 T_marker（标定板在相机系）
    T_ends = []
    T_markers = []
    for s in samples:
        pos = s['endpoint_position']
        ori = s['endpoint_orientation']  # qw, qx, qy, qz
        T_end = quat_to_matrix(ori[0], ori[1], ori[2], ori[3], pos[0], pos[1], pos[2])
        T_marker = rvec_tvec_to_matrix(s['marker_rvec'], s['marker_tvec'])
        T_ends.append(T_end)
        T_markers.append(T_marker)

    # 构建相对运动对 A_i, B_i
    A_list, B_list = [], []
    for i in range(n):
        for j in range(i + 1, n):
            # A = T_j_end^{-1} @ T_i_end  (end-effector relative motion)
            A = np.linalg.inv(T_ends[j]) @ T_ends[i]
            # B = T_j_marker @ T_i_marker^{-1}  (marker relative motion in cam)
            B = T_markers[j] @ np.linalg.inv(T_markers[i])
            A_list.append(A)
            B_list.append(B)

    print(f"构建 {len(A_list)} 对运动约束")

    # 求解
    X = solve_hand_eye_tsai(A_list, B_list)
    print("\n=== 求解结果 X (hand2cam = T_end_cam) ===")
    print(X.round(6))
    print(f"\n平移 (m): tx={X[0,3]*1000:.1f}mm  ty={X[1,3]*1000:.1f}mm  tz={X[2,3]*1000:.1f}mm")

    # 重投影误差
    mean_err, max_err, marker_pos = reprojection_error(X, T_ends, T_markers)
    print(f"\n标定板在base系位置（应一致）: {marker_pos.round(4)}")
    print(f"重投影误差: mean={mean_err*1000:.1f}mm  max={max_err*1000:.1f}mm")
    if mean_err > 0.010:
        print("⚠ 误差偏大(>10mm)，可能有: 标定板移动、姿态相似(需更多不同姿态)、内参不准")
    else:
        print("✓ 误差合理")

    # 对比旧矩阵
    if current_yaml:
        try:
            with open(current_yaml) as f:
                old = yaml.safe_load(f)
            X_old = np.array(old['hand2cam_tf_matrix'])
            print(f"\n=== 与旧矩阵对比 ===")
            print(f"旧平移: tx={X_old[0,3]*1000:.1f}mm  ty={X_old[1,3]*1000:.1f}mm  tz={X_old[2,3]*1000:.1f}mm")
            print(f"新平移: tx={X[0,3]*1000:.1f}mm  ty={X[1,3]*1000:.1f}mm  tz={X[2,3]*1000:.1f}mm")
            dt = X[:3,3] - X_old[:3,3]
            print(f"平移差: {dt.round(4)} m")
        except Exception:
            pass

    # 写出结果
    result = {
        'hand2cam_tf_matrix': X.tolist(),
        'calibration_note': f'Tsai AX=XB, {n} poses, mean_err={mean_err*1000:.1f}mm'
    }
    with open(output_yaml, 'w') as f:
        yaml.dump(result, f)
    print(f"\n已保存新矩阵到 {output_yaml}")
    print("替换命令：")
    print(f"  cp {output_yaml} /home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml")
    print("  (同时更新 /ws/docs/真机/received/camera_info.yaml)")

    return X


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(description="手眼标定求解器")
    ap.add_argument("data", help="calibration_data.yaml (采集脚本输出)")
    ap.add_argument("--output", default="camera_info_new.yaml", help="输出文件")
    ap.add_argument("--current", default=None, help="当前 camera_info.yaml，用于对比")
    args = ap.parse_args()
    solve(args.data, args.output, args.current)
