# CLAUDE.md

本文件在每次会话自动加载，用来给 AI 助手 / agent 建立**项目大背景**，无需用户每次重复解释。

## 项目大背景（务必先读）

这是一个**多模块仓库**，围绕"USB 深度相机采集点云 → GPD 输出机械臂抓取位姿"这条链路：

- **模块 A — GPD 抓取位姿算法（仓库主体）**：Grasp Pose Detection。输入点云（`.pcd` 或内存 `util::Cloud`），输出两指夹爪的 6-DOF 抓取位姿 + 分数。大脑是 `GraspDetector`（`include/gpd/grasp_detector.h`、`src/gpd/grasp_detector.cpp`）。它不是相机驱动，也不是机械臂控制系统。
- **模块 B — USB 深度相机驱动 / 取流**：把相机数据取出（深度/RGB-D/点云）。目前涉及光鉴 **Aurora930**。
  存在**两套驱动**：厂商原生驱动发 `/aurora/points2`（代码默认值）；机械臂自带的
  `peripherals depth_camera.launch.py` 发 `/depth_cam/depth_registered/points`，**真机实际用后者**。
- **模块 C — 桥接项目（相机点云 → GPD 可用 `.pcd`）**，两个实现：
  - `aurora930_ros2_pcd_bridge/`：ROS2 包，订阅点云话题存 PCD（默认 `/aurora/points2`，真机需改传）。
  - `usb_depth_camera_pcd_bridge/`：通用 C++ 最小工程，默认 Mock 点云，接真实相机时替换 `UsbCameraAdapterStub`。

数据流：`USB 深度相机 → 桥接生成 .pcd → GPD 输出 6-DOF 抓取位姿 → 机械臂执行（不在本仓库）`。

**权威详情见 [`docs/项目背景与架构.md`](docs/项目背景与架构.md)。开始工作前请先阅读该文件。**

## 部署注意

- 常见部署为树莓派 + 机械臂。`CMakeLists.txt` 默认带 `-march=native -mtune=intel -mavx2` 等 Intel/x86 优化，**不适合树莓派 ARM 直接编译**。
- 树莓派优先用 Eigen/LeNet 分类器；OpenVINO 偏向 Intel。

## 常用命令（真机 / ROS2）

工作区在 `/ws/deptrum_ws`，ROS2 版本 humble。桥接包 `/ws/deptrum_ws/src/aurora930_ros2_pcd_bridge`
是指向仓库根 `/ws/aurora930_ros2_pcd_bridge` 的**软链接**（同一 inode），改一处即两处，
无需手动双写；colcon 编译的就是这份。

```bash
# 1. 编译桥接包（每次改完 C++/launch 都要重编）
cd ~/deptrum_ws        # 即 /ws/deptrum_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aurora930_ros2_pcd_bridge
source install/local_setup.bash

# 2. 启动相机驱动（单独一个终端，保持运行）
#    开发容器用厂商原生驱动，发 /aurora/points2 和 /aurora/rgb/image_raw
#    真机上用的是机械臂自带驱动: ros2 launch peripherals depth_camera.launch.py
#    发 /depth_cam/depth_registered/points，桥接要显式传 topic_name 和 image_topic
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 3. 启动桥接节点：订阅点云存 PCD（save_image 默认 true，会同时存同名照片 .png）
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
  output_dir:=/ws/aurora930_ros2_pcd_bridge/pcd
```

看点云 / 点云与照片对照的完整说明见 [`docs/单独看点云.md`](docs/单独看点云.md)。

## 一键抓取流水线

物体挪位置 / 相机换视角后，跑 `aurora930_ros2_pcd_bridge/run_grasp.sh` 一条命令走完
**采集 → `segment_object.py` 分割定位 → 回填 3 处 workspace → `detect_grasps` → 出图**。
速通步骤见 [`docs/抓取速通指南.md`](docs/抓取速通指南.md)。换物体的 workspace 有 3 处必须一致：
`cfg/aurora930_params.cfg` 的 `workspace` + `workspace_grasps`、`visualize_grasps.py` 顶部
`WORKSPACE`——脚本用 `segment_object.py --emit-workspace`（stdout 只吐 6 个数字、日志走
stderr）自动同步，别手动漏改。

## 项目坑点（非显然，先看）

- **PCD 的 stride 不固定**：Aurora930 存出的 `pcl::PointXYZ` PCD 每点可能是 **12 字节**
  （无 padding）或 16 字节（xyz + 4 pad），取决于 PCL 版本。读 PCD 的 Python 脚本不能硬编码
  `stride=16`，要按 `stride = len(raw) // npts` 从实际字节数推算（`segment_object.py`、
  `visualize_grasps.py`、`compare_pcd_photo.py` 均已按此实现）。硬编码会 reshape 报错。
- **桥接包是软链接**：`deptrum_ws/src/aurora930_ros2_pcd_bridge` → `/ws/aurora930_ros2_pcd_bridge`
  同一 inode，改一处即两处，无需双写（旧文档里"两边同步"的说法已过时）。
- **抓取位姿是相机坐标系**：`grasps.csv` 的位置/朝向都在相机系下，接机械臂前还要做手眼标定 +
  坐标变换，见 `docs/从USB深度相机到树莓派机械臂部署步骤.md`。

## 约定

- 提交信息：`type: 中文描述`（type 用 feat/fix/docs/refactor/chore）。
- 本仓库已无嵌套 Git 仓库：`deptrum_ws/src/deptrum-ros-driver` 原是内网 GitLab 的独立仓库，
  现已去 git 化，作为普通目录由本仓库统一管理。
- 更多规则见 `.clinerules`。
