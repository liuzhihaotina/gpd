#!/usr/bin/env python3
"""手眼标定数据采集脚本 (eye-in-hand)

需要 5+ 个不同手臂姿态，对固定在桌面的二维码标定板拍照。

使用：
1. 标定板平放桌面固定，确保不会移动
2. 运行此脚本，按提示移动手臂到不同姿态
3. 每个姿态按空格采集：记录 FK + 检测二维码位姿
4. 采集 5+ 组后，生成 calibration_data.yaml 供求解器使用

依赖：
  - ROS2 服务 /kinematics/get_current_pose
  - 深度相机话题 /depth_cam/rgb/image_raw
  - cv2.aruco (OpenCV contrib)
"""
import sys
import yaml
import numpy as np
import cv2
from cv2 import aruco

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    from kinematics_msgs.srv import GetRobotPose
except ImportError:
    print("需要 ROS2 环境。请在机械臂容器里运行，先 source ros2_ws/install/setup.bash", file=sys.stderr)
    sys.exit(1)


# ============ 标定板参数（根据实际标定板调整）============
ARUCO_DICT = aruco.DICT_APRILTAG_36h11  # 实测: 厂商标定板是 AprilTag 36h11
MARKER_ID = 100  # 实测: 标定板 ID=100
MARKER_SIZE = 0.022  # 标记边长(m) — 实测 2.2cm

# 相机内参（从 camera_info 话题或厂商文档获取）
# 这里用占位值，实际运行前需要替换成真实内参
CAMERA_MATRIX = np.array([
    [418.425, 0,       328.487],
    [0,       419.242, 183.360],
    [0,       0,       1.0    ]
], dtype=float)
DIST_COEFFS = np.array([0.005807, -0.043765, 0.000171, 0.00000428, 0.025967])


class CalibCollector(Node):
    def __init__(self):
        super().__init__('hand_eye_calib_collector')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image, '/depth_cam/rgb/image_raw', self.image_callback, 10)
        self.fk_client = self.create_client(GetRobotPose, '/kinematics/get_current_pose')
        
        self.latest_image = None
        self.aruco_dict = aruco.getPredefinedDictionary(ARUCO_DICT)
        self.aruco_params = aruco.DetectorParameters()
        self.samples = []
        
        self.get_logger().info("=== 手眼标定数据采集 ===")
        self.get_logger().info(f"标定板：ArUco {ARUCO_DICT} ID={MARKER_ID} size={MARKER_SIZE}m")
        self.get_logger().info("操作：移动手臂到不同姿态，按空格采集，按 q 结束并保存")
        
        # 等待服务
        while not self.fk_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待 /kinematics/get_current_pose 服务...')
    
    def image_callback(self, msg):
        self.latest_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
    
    def scan_all_dicts(self, img):
        """诊断模式：遍历所有 ArUco 字典，找出标定板实际用的字典和 ID。"""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        candidates = [
            ('DICT_4X4_50', aruco.DICT_4X4_50),
            ('DICT_4X4_100', aruco.DICT_4X4_100),
            ('DICT_4X4_250', aruco.DICT_4X4_250),
            ('DICT_4X4_1000', aruco.DICT_4X4_1000),
            ('DICT_5X5_50', aruco.DICT_5X5_50),
            ('DICT_5X5_100', aruco.DICT_5X5_100),
            ('DICT_5X5_250', aruco.DICT_5X5_250),
            ('DICT_5X5_1000', aruco.DICT_5X5_1000),
            ('DICT_6X6_50', aruco.DICT_6X6_50),
            ('DICT_6X6_100', aruco.DICT_6X6_100),
            ('DICT_6X6_250', aruco.DICT_6X6_250),
            ('DICT_6X6_1000', aruco.DICT_6X6_1000),
            ('DICT_7X7_50', aruco.DICT_7X7_50),
            ('DICT_7X7_100', aruco.DICT_7X7_100),
            ('DICT_7X7_250', aruco.DICT_7X7_250),
            ('DICT_7X7_1000', aruco.DICT_7X7_1000),
            ('DICT_ARUCO_ORIGINAL', aruco.DICT_ARUCO_ORIGINAL),
            ('DICT_APRILTAG_16h5', aruco.DICT_APRILTAG_16h5),
            ('DICT_APRILTAG_25h9', aruco.DICT_APRILTAG_25h9),
            ('DICT_APRILTAG_36h10', aruco.DICT_APRILTAG_36h10),
            ('DICT_APRILTAG_36h11', aruco.DICT_APRILTAG_36h11),
        ]
        hits = []
        for name, dict_id in candidates:
            d = aruco.getPredefinedDictionary(dict_id)
            corners, ids, _ = aruco.detectMarkers(gray, d, parameters=self.aruco_params)
            if ids is not None and len(ids) > 0:
                hits.append((name, dict_id, sorted(int(i) for i in ids.flatten())))
        return hits

    def detect_marker(self, img):
        """检测二维码，返回 (rvec, tvec) 或 None"""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        
        if ids is None or MARKER_ID not in ids:
            return None
        
        idx = np.where(ids.flatten() == MARKER_ID)[0][0]
        marker_corners = corners[idx].reshape(4, 2)

        # OpenCV 4.7+ 移除了 estimatePoseSingleMarkers，用 solvePnP 等价实现。
        # ArUco 角点顺序：左上→右上→右下→左下，标记坐标系原点在中心、Z 朝外。
        h = MARKER_SIZE / 2.0
        obj_pts = np.array([
            [-h,  h, 0.0],
            [ h,  h, 0.0],
            [ h, -h, 0.0],
            [-h, -h, 0.0],
        ], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            obj_pts, marker_corners.astype(np.float64),
            CAMERA_MATRIX, DIST_COEFFS, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None

        # 画出检测结果
        vis = img.copy()
        aruco.drawDetectedMarkers(vis, corners, ids)
        cv2.drawFrameAxes(vis, CAMERA_MATRIX, DIST_COEFFS, rvec, tvec, MARKER_SIZE * 0.5)
        cv2.imshow("Detected Marker", vis)

        return rvec.flatten(), tvec.flatten()
    
    def get_current_fk(self):
        """调用 FK 服务获取当前末端位姿"""
        req = GetRobotPose.Request()
        future = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if future.result() is None:
            self.get_logger().error("FK 服务调用失败")
            return None
        pose = future.result().pose
        return {
            'position': [pose.position.x, pose.position.y, pose.position.z],
            'orientation': [pose.orientation.w, pose.orientation.x, 
                           pose.orientation.y, pose.orientation.z]
        }
    
    def collect_sample(self):
        """采集一组数据：FK + 二维码位姿"""
        if self.latest_image is None:
            self.get_logger().warn("未收到图像，跳过")
            return False
        
        # 检测二维码
        result = self.detect_marker(self.latest_image)
        if result is None:
            self.get_logger().warn("未检测到二维码，换个角度或距离再试")
            return False
        
        rvec, tvec = result
        
        # 获取 FK
        fk = self.get_current_fk()
        if fk is None:
            return False
        
        sample = {
            'endpoint_position': [float(v) for v in fk['position']],
            'endpoint_orientation': [float(v) for v in fk['orientation']],  # qw,qx,qy,qz
            'marker_rvec': [float(v) for v in rvec],
            'marker_tvec': [float(v) for v in tvec],
        }
        self.samples.append(sample)
        dist = float(np.linalg.norm(tvec))
        self.get_logger().info(
            f"✓ 第 {len(self.samples)} 组: 标定板距相机 {dist*100:.1f}cm, "
            f"末端 xyz={np.round(fk['position'], 3).tolist()}")
        return True
    
    def save_data(self, path='calibration_data.yaml'):
        """保存采集数据"""
        data = {
            'marker_size': float(MARKER_SIZE),
            'marker_id': int(MARKER_ID),
            'aruco_dict': int(ARUCO_DICT),
            'camera_matrix': CAMERA_MATRIX.tolist(),
            'dist_coeffs': DIST_COEFFS.tolist(),
            'samples': self.samples
        }
        with open(path, 'w') as f:
            yaml.dump(data, f)
        self.get_logger().info(f"已保存 {len(self.samples)} 组数据到 {path}")
    
    def run(self):
        """主循环：显示图像，等待空格采集"""
        cv2.namedWindow("Detected Marker", cv2.WINDOW_NORMAL)
        self.get_logger().info("按空格采集当前姿态，按 d 诊断字典，按 q 退出")
        
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            
            if self.latest_image is not None:
                # 实时显示检测
                img = self.latest_image.copy()
                result = self.detect_marker(img)
                if result is None:
                    cv2.putText(img, "No marker detected", (10, 30),
                               cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
                    cv2.imshow("Detected Marker", img)
            
            key = cv2.waitKey(10) & 0xFF
            if key == ord(' '):
                self.collect_sample()
            elif key == ord('d'):
                # 诊断：扫描所有字典，定位标定板真实的字典类型和 ID
                if self.latest_image is None:
                    self.get_logger().warn("还没收到图像")
                    continue
                cv2.imwrite('/tmp/calib_frame.png', self.latest_image)
                hits = self.scan_all_dicts(self.latest_image)
                if not hits:
                    self.get_logger().warn(
                        "所有字典都没检测到。检查: 标定板是否在画面内/够大/不反光/不过曝; "
                        "已存当前帧到 /tmp/calib_frame.png 可发回分析")
                else:
                    self.get_logger().info("检测到以下字典:")
                    for name, dict_id, found_ids in hits:
                        self.get_logger().info(f"  {name} (值={dict_id}) -> ID {found_ids}")
                    self.get_logger().info(
                        "把脚本顶部 ARUCO_DICT / MARKER_ID 改成上面命中的值再重跑")
            elif key == ord('q'):
                break
        
        cv2.destroyAllWindows()
        
        if len(self.samples) >= 5:
            self.save_data()
        else:
            self.get_logger().warn(f"只采集了 {len(self.samples)} 组，至少需要 5 组")


def main():
    rclpy.init()
    node = CalibCollector()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
