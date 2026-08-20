# 项目结构总览

## 快速导航

📂 **核心模块**
- [GPD算法](#gpd-核心算法) - 抓取检测器
- [Aurora930桥接](#aurora930-桥接) - 相机集成
- [神经网络模型](#模型) - OpenVINO/LeNet

📚 **文档中心**
- [快速开始](docs/抓取速通指南.md) - 5分钟上手
- [完整文档](docs/README.md) - 全部文档索引
- [AI助手](CLAUDE.md) - 项目背景（自动加载）

🔧 **工具和配置**
- [Python工具](#python-工具) - 采集/分析/标定
- [配置文件](#配置文件) - 参数调整
- [训练工具](#训练工具) - 自定义模型

## 目录结构

```
gpd/ (257MB)
│
├─📁 src/                      380KB    GPD核心算法实现
│  ├── detect_grasps.cpp                主程序入口
│  └── gpd/                             核心库(抓取检测器、候选生成等)
│
├─📁 include/gpd/              248KB    C++头文件
│  └── grasp_detector.h                 抓取检测器主类
│
├─📁 aurora930_ros2_pcd_bridge/ 236KB   🔌 Aurora930相机桥接(主要使用)
│  ├── run_grasp.sh                     ⚡一键抓取脚本
│  ├── segment_object.py                自动分割定位
│  ├── visualize_grasps.py              抓取可视化
│  ├── interactive_capture.py           交互式采集工具
│  ├── hand_eye_calib_*.py              手眼标定工具
│  ├── src/pc2_to_pcd_node.cpp          ROS2订阅节点
│  └── README.md                        工具索引
│
├─📁 deptrum_ws/               24MB     🔄 ROS2工作区
│  └── src/
│      ├── aurora930_ros2_pcd_bridge    → 软链接到上述目录
│      └── deptrum-ros-driver/          Aurora930相机ROS2驱动(21MB SDK)
│
├─📁 models/                   21MB     🤖 神经网络模型
│  ├── openvino/fp16/          7MB      OpenVINO半精度(推荐)
│  ├── lenet/15channels/       14MB     LeNet CPU版(备选)
│  └── README.md                        模型选择指南
│
├─📁 cfg/                      80KB     ⚙️ 配置文件(8个核心配置)
│  ├── aurora930_params.cfg             Aurora930专用配置
│  ├── eigen_params.cfg                 默认配置
│  └── README.md                        配置说明
│
├─📁 docs/                     756KB    📚 完整文档
│  ├── README.md                        文档导航中心
│  ├── 抓取速通指南.md                   ⚡快速上手
│  ├── 项目背景与架构.md                 架构说明
│  ├── D435i/                           Intel相机(备用)
│  ├── 真机/                            真机部署经验
│  ├── 相机问题排查/                     故障诊断
│  └── 点云质量提升/                     优化方案
│
├─📁 pytorch/                  80KB     🔧 训练工具集
│  ├── README.md                        训练流程说明
│  ├── train_net.py                     主训练脚本
│  ├── torch_to_onnx.py                 模型转换
│  └── reshape_hdf5.py等                数据预处理
│
├─📁 readme/                   1.8MB    📷 README图片资源
├─📁 tutorials/                140KB    示例点云(krylon.pcd)
├─📁 gpd_screenshots/          496KB    示例输出结果
├─📁 contrib/                  16KB     第三方工具(坐标变换)
├─📁 scripts/                  <10KB    脚本工具(setup_ws.sh)
│
├─📄 README.md                          项目主README
├─📄 CLAUDE.md                          AI助手上下文
├─📄 PROJECT_STRUCTURE.md               本文档
├─📄 CLEANUP_SUMMARY.md                 精简总结
└─📄 CMakeLists.txt                     GPD编译配置
```

## 核心模块详解

### GPD 核心算法

**位置**: `src/gpd/`, `include/gpd/`

**核心类**:
- `GraspDetector` - 主检测器
- `CandidatesGenerator` - 候选生成
- `Classifier` - 神经网络分类器

**编译**:
```bash
mkdir build && cd build
cmake ..
make -j
```

**使用**:
```bash
./build/detect_grasps cfg/eigen_params.cfg tutorials/krylon.pcd
```

### Aurora930 桥接

**位置**: `aurora930_ros2_pcd_bridge/`

**数据流**:
```
Aurora930相机 → /aurora/points2 → pc2_to_pcd_node → .pcd文件
```

**一键抓取**:
```bash
./aurora930_ros2_pcd_bridge/run_grasp.sh
# 自动: 采集 → 分割 → 检测 → 可视化
```

**核心工具**: 13个Python脚本 + 1个C++ ROS2节点

详见: [aurora930_ros2_pcd_bridge/README.md](aurora930_ros2_pcd_bridge/README.md)

### 模型

**位置**: `models/`

**推荐**: OpenVINO fp16 (7MB, Intel CPU/GPU优化)

**备选**: LeNet 15通道 (14MB, 纯CPU, 无需额外依赖)

详见: [models/README.md](models/README.md)

### 配置文件

**位置**: `cfg/`

**主要配置**:
- `aurora930_params.cfg` - 真机使用
- `eigen_params.cfg` - 示例测试

**关键参数**:
- workspace - 工作空间范围(自动计算)
- camera_position - 相机位置
- num_samples - 采样点数

详见: [cfg/README.md](cfg/README.md)

### Python 工具

**位置**: `aurora930_ros2_pcd_bridge/*.py`

**分类**:
- **采集**: interactive_capture.py, multi_frame_fusion.py
- **抓取**: run_grasp.sh, segment_object.py, visualize_grasps.py
- **标定**: hand_eye_calib_collect.py, hand_eye_calib_solve.py
- **分析**: compare_pcd_photo.py, analyze_captures.py

### 训练工具

**位置**: `pytorch/`

**流程**:
```bash
# 1. 生成数据
../build/generate_data ../cfg/generate_data.cfg

# 2. 训练
python train_net.py train.h5 test.h5 15

# 3. 转换
python torch_to_onnx.py model.pwf model.onnx 15
```

详见: [pytorch/README.md](pytorch/README.md)

## 数据流

### 点云采集
```
Aurora930相机
  ↓ USB
ROS2驱动(deptrum-ros-driver)
  ↓ /aurora/points2 (PointCloud2)
pc2_to_pcd_node
  ↓ 保存
.pcd文件 + .png图像
```

### 抓取检测
```
.pcd文件
  ↓ 读取
segment_object.py (自动分割)
  ↓ 计算workspace
detect_grasps (GPD主程序)
  ↓ 神经网络分类
grasps.csv (抓取位姿)
  ↓ 可视化
grasp_best.png
```

### 机械臂执行
```
grasps.csv (相机坐标系)
  ↓ 手眼标定矩阵
gpd_pose_to_arm.py
  ↓ 转换到基座坐标系
机械臂控制指令
```

## 快速开始

### 1. 测试示例
```bash
# 编译
mkdir build && cd build
cmake ..
make -j

# 运行示例
./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

### 2. 真机抓取
```bash
# 终端1: 启动相机
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 终端2: 一键抓取
cd aurora930_ros2_pcd_bridge
./run_grasp.sh
```

### 3. 查看文档
- [抓取速通指南](docs/抓取速通指南.md) - 最快路径
- [完整文档索引](docs/README.md) - 按主题分类

## 软链接说明

`deptrum_ws/src/aurora930_ros2_pcd_bridge` → `aurora930_ros2_pcd_bridge/`

这是软链接(同一inode)，修改任一处代码，另一处自动同步。
colcon编译的就是这份代码，无需手动复制。

## 依赖关系

```
GPD主程序
  ├─ PCL 1.9+
  ├─ Eigen 3.0+
  ├─ OpenCV 3.4+
  └─ OpenVINO (可选,推荐)

ROS2桥接
  ├─ ROS2 Humble
  ├─ sensor_msgs
  ├─ cv_bridge
  └─ Aurora930驱动

Python工具
  ├─ numpy
  ├─ opencv-python
  └─ rclpy (ROS2)
```

## 精简说明

本仓库已优化至257MB (原930MB):
- 删除编译产物、IDE缓存
- 删除冗余模型(Caffe/fp32/双视角)
- 删除历史数据和大示例
- 保留核心功能和完整文档

详见: [CLEANUP_SUMMARY.md](CLEANUP_SUMMARY.md)

## 许可证

见 [LICENSE.md](LICENSE.md)
