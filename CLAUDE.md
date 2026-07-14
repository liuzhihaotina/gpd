# CLAUDE.md

本文件在每次会话自动加载，用来给 AI 助手 / agent 建立**项目大背景**，无需用户每次重复解释。

## 项目大背景（务必先读）

这是一个**多模块仓库**，围绕"USB 深度相机采集点云 → GPD 输出机械臂抓取位姿"这条链路：

- **模块 A — GPD 抓取位姿算法（仓库主体）**：Grasp Pose Detection。输入点云（`.pcd` 或内存 `util::Cloud`），输出两指夹爪的 6-DOF 抓取位姿 + 分数。大脑是 `GraspDetector`（`include/gpd/grasp_detector.h`、`src/gpd/grasp_detector.cpp`）。它不是相机驱动，也不是机械臂控制系统。
- **模块 B — USB 深度相机驱动 / 取流**：把相机数据取出（深度/RGB-D/点云）。目前涉及光鉴 **Aurora930**，其 ROS2 驱动默认发布 `/aurora/points2`（`sensor_msgs/msg/PointCloud2`）。
- **模块 C — 桥接项目（相机点云 → GPD 可用 `.pcd`）**，两个实现：
  - `aurora930_ros2_pcd_bridge/`：ROS2 包，订阅 `/aurora/points2` 存 PCD。
  - `usb_depth_camera_pcd_bridge/`：通用 C++ 最小工程，默认 Mock 点云，接真实相机时替换 `UsbCameraAdapterStub`。

数据流：`USB 深度相机 → 桥接生成 .pcd → GPD 输出 6-DOF 抓取位姿 → 机械臂执行（不在本仓库）`。

**权威详情见 [`docs/项目背景与架构.md`](docs/项目背景与架构.md)。开始工作前请先阅读该文件。**

## 部署注意

- 常见部署为树莓派 + 机械臂。`CMakeLists.txt` 默认带 `-march=native -mtune=intel -mavx2` 等 Intel/x86 优化，**不适合树莓派 ARM 直接编译**。
- 树莓派优先用 Eigen/LeNet 分类器；OpenVINO 偏向 Intel。

## 常用命令（真机 / ROS2）

工作区在 `/ws/deptrum_ws`，ROS2 版本 humble。桥接包有两份副本：仓库根
`/ws/aurora930_ros2_pcd_bridge` 是 git 源，`/ws/deptrum_ws/src/aurora930_ros2_pcd_bridge`
是 colcon 编译用的副本——**改代码要两边同步**，colcon 编译的是后者。

```bash
# 1. 编译桥接包（每次改完 C++/launch 都要重编）
cd ~/deptrum_ws        # 即 /ws/deptrum_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aurora930_ros2_pcd_bridge
source install/local_setup.bash

# 2. 启动 Aurora930 相机驱动（单独一个终端，保持运行）
#    默认 align_mode=true（RGB 与深度对齐），发布点云 /aurora/points2 和照片 /aurora/rgb/image_raw
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 3. 启动桥接节点：订阅点云存 PCD（save_image 默认 true，会同时存同名照片 .png）
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
  output_dir:=/ws/aurora930_ros2_pcd_bridge/pcd
```

看点云 / 点云与照片对照的完整说明见 [`docs/单独看点云.md`](docs/单独看点云.md)。

## 约定

- 提交信息：`type: 中文描述`（type 用 feat/fix/docs/refactor/chore）。
- 嵌套 Git 仓库作为独立仓库分别处理，勿混入当前仓库提交。
- 更多规则见 `.clinerules`。
