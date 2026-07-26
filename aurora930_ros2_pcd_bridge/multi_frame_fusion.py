#!/usr/bin/env python3
"""多帧点云融合降噪（层2）

ToF 相机对弱反射材质（木头）点云质量不稳定，单帧木块点数 46~191 波动。
多帧融合策略：
  1. 连采 N 帧（save_every_frame:=true，约 1 秒采 10 帧）
  2. 粗配准：RANSAC 桌面对齐（假设桌面不动，手臂静止）
  3. 精配准：ICP（可选，如果手臂微动）
  4. 拼接后体素滤波 + SOR 离群点剔除
  5. 输出稳定点云

优势：
  - 不依赖相机驱动改动
  - 利用时序冗余，单帧缺失点在其他帧补齐
  - 随机噪声在多帧平均下降低

使用：
  python3 multi_frame_fusion.py <dir_with_pcds> --output fused.pcd --num 10
"""
import sys
import argparse
import numpy as np
from pathlib import Path
import struct


def load_pcd(path):
    """加载 PCD（ASCII 或 binary），返回 (xyz, rgb)。
    rgb 可能为 None（深度点云通常无颜色）。
    """
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            if not line or line.startswith('DATA'):
                data_type = line.split()[-1] if line else 'ascii'
                break
            if ' ' in line:
                k, v = line.split(maxsplit=1)
                header[k] = v
        
        npts = int(header.get('POINTS', 0))
        if npts == 0:
            return np.empty((0, 3)), None
        
        if data_type == 'binary':
            raw = f.read()
            stride = len(raw) // npts
            buf = np.frombuffer(raw[:npts * stride], dtype=np.uint8).reshape(npts, stride)
            xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
            rgb = None  # 深度相机通常无 RGB
        else:  # ascii
            pts = []
            for _ in range(npts):
                line = f.readline().decode('ascii', errors='ignore').strip()
                if not line:
                    continue
                vals = line.split()
                pts.append([float(vals[0]), float(vals[1]), float(vals[2])])
            xyz = np.array(pts, dtype=np.float64)
            rgb = None
    
    # 过滤非法点
    valid = np.isfinite(xyz).all(axis=1)
    return xyz[valid], None


def ransac_plane(pts, thresh=0.006, iters=300):
    """RANSAC 平面拟合，返回 (mask, normal, d)。
    平面方程: n·p + d = 0, ‖n‖=1, n[2]>0（朝上）
    """
    rng = np.random.default_rng(42)
    n = len(pts)
    if n < 100:
        return np.zeros(n, dtype=bool), np.array([0, 0, 1]), 0.0
    
    best_mask, best_n, best_d, best_cnt = None, None, None, -1
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        p0, p1, p2 = pts[idx]
        nm = np.cross(p1 - p0, p2 - p0)
        nn = np.linalg.norm(nm)
        if nn < 1e-9:
            continue
        nm /= nn
        d = -nm.dot(p0)
        if nm[2] < 0:  # 法向朝上
            nm, d = -nm, -d
        
        dist = np.abs(pts.dot(nm) + d)
        mask = dist < thresh
        cnt = int(mask.sum())
        if cnt > best_cnt:
            best_cnt, best_mask, best_n, best_d = cnt, mask, nm, d
    
    return best_mask, best_n, best_d


def align_to_plane(pts, target_normal, target_d):
    """把点云平移+旋转，让平面对齐到 z=0（target_normal=[0,0,1], target_d=0）。
    返回变换后的点云。
    """
    # 当前平面重心
    plane_mask, cur_n, cur_d = ransac_plane(pts)
    if plane_mask.sum() < 100:
        return pts  # 检测失败，不变换
    
    plane_pts = pts[plane_mask]
    centroid = plane_pts.mean(axis=0)
    
    # 平移：让平面重心移到 xy 平面
    pts_shifted = pts - centroid
    
    # 旋转：让法向对齐到 [0,0,1]
    cur_n = cur_n / np.linalg.norm(cur_n)
    axis = np.cross(cur_n, target_normal)
    axis_len = np.linalg.norm(axis)
    if axis_len < 1e-6:  # 已经平行
        angle = 0.0
    else:
        axis /= axis_len
        angle = np.arccos(np.clip(cur_n.dot(target_normal), -1, 1))
    
    if abs(angle) > 1e-6:
        # Rodrigues 旋转
        K = np.array([[0, -axis[2], axis[1]],
                      [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
        R = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K
        pts_aligned = (R @ pts_shifted.T).T
    else:
        pts_aligned = pts_shifted
    
    return pts_aligned


def icp_simple(src, tgt, max_iter=20, thresh=0.01):
    """简易 ICP：假设已经粗对齐，只做微调。
    返回变换后的 src。
    """
    from scipy.spatial import cKDTree
    
    tree = cKDTree(tgt)
    pts = src.copy()
    
    for _ in range(max_iter):
        dists, idxs = tree.query(pts, k=1)
        close = dists < thresh
        if close.sum() < 10:
            break
        
        src_match = pts[close]
        tgt_match = tgt[idxs[close]]
        
        # 估计变换（刚体：R + t）
        src_c = src_match.mean(axis=0)
        tgt_c = tgt_match.mean(axis=0)
        src_centered = src_match - src_c
        tgt_centered = tgt_match - tgt_c
        
        H = src_centered.T @ tgt_centered
        U, S, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T
        t = tgt_c - R @ src_c
        
        pts = (R @ pts.T).T + t
        
        # 收敛判断
        if np.linalg.norm(t) < 0.0001:
            break
    
    return pts


def voxel_downsample(pts, voxel_size=0.003):
    """体素下采样（取每个体素的质心）"""
    if len(pts) == 0:
        return pts
    
    # 量化到体素坐标
    voxel_idx = np.floor(pts / voxel_size).astype(np.int32)
    
    # 用字典去重
    voxel_dict = {}
    for i, v in enumerate(voxel_idx):
        key = tuple(v)
        if key not in voxel_dict:
            voxel_dict[key] = []
        voxel_dict[key].append(pts[i])
    
    # 每个体素取质心
    downsampled = []
    for voxel_pts in voxel_dict.values():
        downsampled.append(np.mean(voxel_pts, axis=0))
    
    return np.array(downsampled)


def sor_filter(pts, k=20, std_ratio=1.0):
    """统计离群点剔除（Statistical Outlier Removal）。
    对每点找 k 近邻，算距离均值，超过 mean + std_ratio*std 的剔除。
    """
    if len(pts) < k:
        return pts
    
    from scipy.spatial import cKDTree
    tree = cKDTree(pts)
    dists, _ = tree.query(pts, k=k + 1)  # k+1 因为第一个是自己
    mean_dists = dists[:, 1:].mean(axis=1)  # 跳过自己
    
    global_mean = mean_dists.mean()
    global_std = mean_dists.std()
    thresh = global_mean + std_ratio * global_std
    
    inliers = mean_dists < thresh
    return pts[inliers]


def save_pcd(pts, path):
    """保存为 ASCII PCD"""
    with open(path, 'w') as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z\n")
        f.write("SIZE 4 4 4\n")
        f.write("TYPE F F F\n")
        f.write("COUNT 1 1 1\n")
        f.write(f"WIDTH {len(pts)}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {len(pts)}\n")
        f.write("DATA ascii\n")
        for p in pts:
            f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")


def fuse_frames(pcd_files, use_icp=False, voxel=0.003, sor_k=20, sor_std=1.0):
    """融合多帧点云。
    
    Args:
        pcd_files: PCD 文件路径列表
        use_icp: 是否用 ICP 精配准（手臂静止可关闭）
        voxel: 体素大小(m)
        sor_k: SOR 近邻数
        sor_std: SOR 标准差倍数
    
    Returns:
        fused_pts: 融合后的点云
    """
    print(f"加载 {len(pcd_files)} 帧点云...")
    
    frames = []
    for i, f in enumerate(pcd_files):
        pts, _ = load_pcd(f)
        if len(pts) < 10:
            print(f"  [{i}] {Path(f).name}: {len(pts)} pts (too few, skip)")
            continue
        frames.append(pts)
        print(f"  [{i}] {Path(f).name}: {len(pts)} pts")
    
    if not frames:
        print("无有效帧")
        return np.empty((0, 3))
    
    print(f"\n粗配准：RANSAC 桌面对齐...")
    # 选第一帧作为参考
    ref = frames[0]
    aligned = [ref]
    
    for i, pts in enumerate(frames[1:], 1):
        pts_aligned = align_to_plane(pts, np.array([0, 0, 1]), 0.0)
        if use_icp and len(pts_aligned) > 50 and len(ref) > 50:
            print(f"  [{i}] ICP 精配准...")
            pts_aligned = icp_simple(pts_aligned, ref)
        aligned.append(pts_aligned)
    
    # 拼接
    fused = np.vstack(aligned)
    print(f"\n拼接后: {len(fused)} pts")
    
    # 体素下采样
    if voxel > 0:
        fused = voxel_downsample(fused, voxel)
        print(f"体素下采样 ({voxel*1000:.1f}mm): {len(fused)} pts")
    
    # SOR 滤波
    if sor_k > 0:
        fused = sor_filter(fused, k=sor_k, std_ratio=sor_std)
        print(f"SOR 滤波 (k={sor_k}, std={sor_std}): {len(fused)} pts")
    
    return fused


def main():
    ap = argparse.ArgumentParser(description="多帧点云融合降噪")
    ap.add_argument("input", help="目录（包含多个 PCD）或单个 PCD")
    ap.add_argument("--output", default="fused.pcd", help="输出文件")
    ap.add_argument("--num", type=int, default=10, help="最多用几帧（按时间倒序取最新 N 帧）")
    ap.add_argument("--icp", action="store_true", help="启用 ICP 精配准（手臂静止可不用）")
    ap.add_argument("--voxel", type=float, default=0.003, help="体素大小(m)")
    ap.add_argument("--sor-k", type=int, default=20, help="SOR 近邻数")
    ap.add_argument("--sor-std", type=float, default=1.0, help="SOR 标准差倍数")
    args = ap.parse_args()
    
    p = Path(args.input)
    if p.is_dir():
        # 取最新 N 个非 _raw.pcd
        pcds = sorted([f for f in p.glob("*.pcd") if not f.name.endswith("_raw.pcd")],
                      key=lambda x: x.stat().st_mtime, reverse=True)[:args.num]
        if not pcds:
            print(f"目录 {p} 下没有 PCD 文件")
            sys.exit(1)
    else:
        pcds = [p]
    
    fused = fuse_frames(pcds, use_icp=args.icp, voxel=args.voxel,
                        sor_k=args.sor_k, sor_std=args.sor_std)
    
    if len(fused) == 0:
        print("融合失败，无有效点")
        sys.exit(1)
    
    save_pcd(fused, args.output)
    print(f"\n✓ 已保存 {len(fused)} pts 到 {args.output}")


if __name__ == '__main__':
    main()
