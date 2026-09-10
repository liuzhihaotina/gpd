# Grasp Pose Detection (GPD)

检测三维点云中的6-DOF抓取位姿（适用于双指夹爪）。本仓库扩展了原始GPD，集成了Aurora930深度相机支持。

> **不了解这个项目？** 看 [`docs/项目认知入门.md`](docs/项目认知入门.md) - 从零建立理解（20 分钟）  
> **架构图导航**: 查看 [`docs/架构理解/`](docs/架构理解/) - 6 张交互式架构图（系统/数据流/工作流/时序/模块/算法）
> **快速开始**: 查看 [`docs/抓取速通指南.md`](docs/抓取速通指南.md) - 一键运行脚本  
> **AI助手**: 查看 [`CLAUDE.md`](CLAUDE.md) - 项目背景和关键信息（每次会话自动加载）  
> **项目结构**: 查看 [`PROJECT_STRUCTURE.md`](PROJECT_STRUCTURE.md) - 完整目录说明

## 核心特性

- ✅ 支持新物体（无需CAD模型）
- ✅ 密集杂乱环境中检测
- ✅ 完整6-DOF位姿输出
- ✅ 多种神经网络框架（OpenVINO推荐）
- ✅ ROS2集成（Aurora930相机）

## 快速使用

### 1. 测试示例点云
```bash
mkdir build && cd build
cmake ..
make -j
./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

### 2. 真机抓取（Aurora930相机）
```bash
# 终端1: 启动相机驱动
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 终端2: 一键抓取
cd aurora930_ros2_pcd_bridge
./run_grasp.sh
```

输出：`grasps.csv`（抓取位姿）和 `grasp_best.png`（可视化）

## 项目模块

```
gpd/
├── src/gpd/              # 核心算法（抓取检测器）
├── models/               # 神经网络模型（OpenVINO/LeNet）
├── cfg/                  # 配置文件
├── aurora930_ros2_pcd_bridge/  # ROS2相机桥接（实际在用）
├── deptrum_ws/           # ROS2工作区
├── docs/                 # 完整文档（按主题索引）
├── pytorch/              # 训练工具
└── tutorials/            # 示例点云
```

## 数据流

```
Aurora930相机 → ROS2驱动(/aurora/points2) → 桥接节点 → PCD文件 → GPD → 抓取位姿
```

## 文档导航

| 文档 | 说明 |
|------|------|
| [项目认知入门](docs/项目认知入门.md) | 🧠 **从零建立理解**（推荐先读） |
| [架构理解](docs/架构理解/) | 🎨 **6 张 Archify 架构图**（系统/数据流/工作流/时序/模块/算法） |
| [抓取速通指南](docs/抓取速通指南.md) | ⚡ 最快上手路径 |
| [项目背景与架构](docs/项目背景与架构.md) | 🏗️ 整体架构说明 |
| [从USB深度相机到树莓派机械臂部署](docs/从USB深度相机到树莓派机械臂部署步骤.md) | 🤖 完整部署流程 |
| [单独看点云](docs/单独看点云.md) | 🔍 调试点云采集 |
| [相机问题排查](docs/相机问题排查/README.md) | 🔧 故障诊断 |
| [D435i相机集成](docs/D435i/README.md) | 📷 备用相机方案 |
| [真机部署经验](docs/真机/README.md) | 🦾 实际案例 |

完整索引: [docs/README.md](docs/README.md)

## 依赖要求

**基础依赖**:
- PCL 1.9+
- Eigen 3.0+
- OpenCV 3.4+

**ROS2部署** (Aurora930):
- ROS2 Humble
- 光鉴Aurora930驱动

**神经网络** (选其一):
- OpenVINO (推荐，Intel CPU/GPU)
- Caffe (Nvidia GPU)
- LeNet (CPU，无需额外依赖)

## 编译选项

```bash
# 默认（LeNet）
cmake ..

# OpenVINO（推荐）
cmake .. -DUSE_OPENVINO=ON

# Caffe
cmake .. -DUSE_CAFFE=ON
```

## 训练自定义模型

查看 [pytorch/README.md](pytorch/README.md) 了解完整训练流程。

简要步骤：
```bash
# 1. 生成训练数据
./build/generate_data cfg/generate_data.cfg

# 2. 训练网络
cd pytorch
python train_net.py train.h5 test.h5 15

# 3. 转换模型
python torch_to_onnx.py model.pwf model.onnx 15
```

## 相关资源

- 原始论文: [Grasp Pose Detection in Point Clouds](http://arxiv.org/abs/1706.09911)
- 原始仓库: [atenpas/gpd](https://github.com/atenpas/gpd)
- ROS包装: [atenpas/gpd_ros](https://github.com/atenpas/gpd_ros/)

## 许可证

见 [LICENSE.md](LICENSE.md)

## 项目精简说明

本仓库已优化：删除编译产物、IDE缓存、冗余模型，保留核心功能。工作区 110MB（不含 .git）。  
详见 [CLEANUP_SUMMARY.md](CLEANUP_SUMMARY.md) 和 [PROJECT_STRUCTURE.md](PROJECT_STRUCTURE.md)
