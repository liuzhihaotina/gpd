#!/usr/bin/env python3
"""D435i 硬件体检（摔机/重装后复验用）。

用法:
    source /opt/ros/humble/setup.bash
    ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true \
        enable_color:=true enable_depth:=true enable_infra1:=true enable_infra2:=true &
    python3 scripts/check_d435i_health.py

判据（D435i @ ~0.15-0.6 m）:
    深度有效率      >= 60 %
    桌面平面残差RMS <= 2.0 mm      (摔弯立体基线会到 5-10 mm)
    红外点阵能量    > 0             (投影器工作)
    加速度模长      900-1100 LSB (≈1 g, IMU 芯片活着)
"""
import glob
import sys
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

TOPICS = {
    "color": ("/camera/camera/color/image_raw", "bgr8"),
    "depth": ("/camera/camera/aligned_depth_to_color/image_raw", "passthrough"),
    "infra1": ("/camera/camera/infra1/image_rect_raw", "passthrough"),
    "infra2": ("/camera/camera/infra2/image_rect_raw", "passthrough"),
}


class Grabber(Node):
    def __init__(self):
        super().__init__("d435i_health")
        self.bridge = CvBridge()
        self.imgs = {}
        for name, (topic, _) in TOPICS.items():
            self.create_subscription(
                Image, topic, lambda m, n=name: self.imgs.__setitem__(n, m), 5
            )


def plane_residual_mm(depth_m, f=605.0):
    h, w = depth_m.shape
    ys, xs = np.mgrid[0:h, 0:w]
    mask = (depth_m > 0.15) & (depth_m < 1.0) & (ys > int(h * 0.78))
    if mask.sum() < 5000:
        return None, 0
    z = depth_m[mask]
    x = (xs[mask] - w / 2) * z / f
    y = (ys[mask] - h / 2) * z / f
    pts = np.stack([x, y, z], 1)
    rng = np.random.default_rng(0)
    best = None
    for _ in range(400):
        p = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = abs(n @ p[0])
        if not 0.05 < d < 1.2:
            continue
        res = np.abs((pts - p[0]) @ n)
        inl = int((res < 0.004).sum())
        if best is None or inl > best[0]:
            best = (inl, res[res < 0.004].std() * 1000.0, inl / len(pts))
    if best is None:
        return None, 0
    return best[1], best[0] / len(pts)


def imu_check():
    acc = None
    for path in glob.glob("/sys/bus/iio/devices/iio:device*"):
        try:
            if open(f"{path}/name").read().strip() != "accel_3d":
                continue
            raw = [
                int(open(f"{path}/in_accel_{a}_raw").read())
                for a in "xyz"
            ]
        except OSError:
            continue
        # iio 的 raw 单位由固件决定，本机实测 1 g ≈ 1000 LSB，只做静态重力判据
        acc = float(np.linalg.norm(raw))
    return acc


def main():
    rclpy.init()
    node = Grabber()
    t0 = time.time()
    while time.time() - t0 < 12 and len(node.imgs) < len(TOPICS):
        rclpy.spin_once(node, timeout_sec=0.1)

    ok = True
    imgs = {}
    for name, (_, enc) in TOPICS.items():
        if name not in node.imgs:
            print(f"FAIL  {name:6s} 无数据（话题未发布或相机未启动）")
            ok = False
            continue
        imgs[name] = node.bridge.imgmsg_to_cv2(node.imgs[name], enc)

    if "color" in imgs:
        print(f"INFO  color  {imgs['color'].shape[1]}x{imgs['color'].shape[0]} "
              f"mean={imgs['color'].mean():.1f}")

    if "depth" in imgs:
        d = imgs["depth"]
        valid = 100.0 * (d > 0).mean()
        p = plane_residual_mm(d.astype(np.float32) / 1000.0)
        print(f"INFO  depth  valid={valid:.1f}%  median={np.median(d[d > 0]):.0f}mm")
        if valid < 60:
            print(f"FAIL  depth 有效率 {valid:.1f}% < 60%")
            ok = False
        if p[0] is not None:
            print(f"INFO  plane  residual_RMS={p[0]:.2f}mm  inliers={p[1] * 100:.1f}%")
            if p[0] > 2.0:
                print(f"FAIL  平面残差 {p[0]:.2f}mm > 2.0mm（疑似立体基线/标定受损）")
                ok = False

    for name in ("infra1", "infra2"):
        if name in imgs:
            img = imgs[name]
            dot = float(np.percentile(img, 99.5) - np.percentile(img, 50))
            print(f"INFO  {name:6s} mean={img.mean():.1f} 点阵对比度={dot:.0f}")
            if dot < 20:
                print(f"FAIL  {name} 看不到投影点阵（投影器或该目失光）")
                ok = False

    acc = imu_check()
    if acc is None:
        print("WARN  IMU 内核节点缺失")
    else:
        print(f"INFO  IMU  |acc|={acc:.0f} LSB（1 g ≈ 1000）")
        if not 900 < acc < 1100:
            print(f"FAIL  IMU 模长 {acc:.0f} LSB 异常（芯片损坏或标定丢失）")
            ok = False

    print("\n结果:", "PASS" if ok else "FAIL")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
