# GPD + ArmPi Ultra 抓取栈

点云抓取检测、ArmPi Ultra 真机抓取、Hailo-10H 端侧蒸馏和 π0.5 VLA 实验的统一工作区。

仓库仍是**单仓管理**：没有嵌套 Git 仓库；代码、配置和文档进 Git，数据、模型权重和生成物不进 Git。

## 仓库定位

| 方向 | 路径 | 现状 |
|---|---|---|
| 经典 GPD 点云抓取 | `src/`、`include/`、`cfg/`、`models/` | C++ / ROS2 主链路，可编译运行 |
| 相机桥接 | `aurora930_ros2_pcd_bridge/`、`usb_depth_camera_pcd_bridge/` | Aurora930 ROS2 桥接实际在用；通用 C++ 桥接是骨架 |
| 学习抓取（ArmPi Ultra） | `tools/diffusion_grasp/` | 专家采集 + BC / Diffusion Policy 真机抓取实验 |
| 纯视觉伺服 | `tools/pure_vision_grasp/` | 离线拟合与回放已验证；真机探针需授权 |
| 外接视觉伺服 / 静态 Owner | `tools/arm_visual_servo_external/` | 安全边界与只读研究，默认 HOLD / NO-GO |
| Hailo-10H 端侧蒸馏 | `docs/加速板/` | w128 HEF 已编好，安全网关和端侧实验记录在案 |
| 通用 VLA（π0.5） | `tools/general_vla/` | 5070 Ti 本地推理、零样本对照完成；LoRA 后训练是下一步 |
| OpenVLA 参考实现 | `openvla/` | 上游代码参考，不作为主运行路径 |

## 快速开始

### 1. 经典 GPD：测试示例点云

```bash
mkdir -p build && cd build
cmake ..
make -j
./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

### 2. 真机抓取：Aurora930 + GPD

```bash
# 终端 1：启动相机驱动
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 终端 2：一键抓取（采集 → 分割 → GPD → 出图）
cd aurora930_ros2_pcd_bridge
./run_grasp.sh
```

输出：`grasps.csv`（抓取位姿）和 `grasp_best.png`（可视化）。

> `grasps.csv` 在**相机坐标系**下，接机械臂前必须做手眼标定与坐标变换。  
> 真机实际使用机械臂自带驱动时，桥接要显式传 `topic_name:=/depth_cam/depth_registered/points` 和 `image_topic:=/depth_cam/rgb/image_raw`，详见 [`docs/真机/实际步骤.md`](docs/真机/实际步骤.md)。

### 3. 学习抓取 / 端侧 / VLA

这些方向各自有独立说明，不要从根目录盲跑：

- [`tools/diffusion_grasp/README.md`](tools/diffusion_grasp/README.md) — ArmPi Ultra 学习抓取、采集、训练、真机执行
- [`tools/pure_vision_grasp/README.md`](tools/pure_vision_grasp/README.md) — 纯视觉伺服离线验证与 A1 探针
- [`tools/general_vla/README.md`](tools/general_vla/README.md) — π0.5 / openpi 本地部署与评估
- [`docs/加速板/README.md`](docs/加速板/README.md) — Hailo-10H 部署与蒸馏

## 项目结构

```text
/ws
├── src/gpd/                    # GPD 核心算法
├── include/gpd/                # 对外头文件
├── cfg/                        # GPD / 相机 / 夹爪配置
├── models/                     # 经典分类器模型说明（权重按需获取）
├── aurora930_ros2_pcd_bridge/  # ROS2 相机桥接 + 一键抓取脚本（实际在用）
├── usb_depth_camera_pcd_bridge/# 通用 C++ 桥接骨架（非 ROS）
├── deptrum_ws/                 # ROS2 工作区；桥接包为软链接
├── docs/
│   ├── 项目背景与架构.md        # 主链路权威说明
│   ├── 项目认知入门.md
│   ├── 抓取速通指南.md
│   ├── 真机/                   # 真机部署、标定、抓取记录
│   ├── 加速板/                 # Hailo-10H 部署、蒸馏、实验
│   └── 数据备份清单.md          # 未入库数据/权重的手动备份清单
├── tools/
│   ├── diffusion_grasp/        # 学习抓取主工作区
│   ├── pure_vision_grasp/      # 纯视觉抓取
│   ├── arm_visual_servo_external/
│   ├── general_vla/            # π0.5 / openpi
│   └── archify-main/、ian-...  # 文档/示意图工具
├── openvla/                    # 上游参考代码
├── pytorch/                    # 经典 GPD 训练工具
└── tutorials/                  # 示例点云
```

`deptrum_ws/src/aurora930_ros2_pcd_bridge` 指向根目录同名目录，是同一 inode 的软链接，改一处即可。

## 当前状态（2026-12）

- **经典 GPD**：C++ / ROS2 主链路可用；树莓派 ARM 编译需去掉 `CMakeLists.txt` 里的 `-march=native`、`-mavx2` 等 x86 选项。
- **学习抓取**：`diffusion_grasp` 已积累多物体真机采集和 BC / 蒸馏实验；权重和数据在仓库外。
- **Hailo-10H**：端侧学生策略定版 `w128`，BC / BC+KD HEF 已编好，设备端约 `0.43 ms/帧`；安全网关已落地。
- **通用 VLA**：`pi05_base` 本地推理通过，零样本跨本体不可用（MAE 128 vs 教师 8.3 pulse），下一步 LoRA 后训练。
- **纯视觉 / 外接伺服**：离线与回放有结果，真机动作仍需授权和安全门禁。

## 数据、权重与仓库体积

以下内容**不进 Git**，需要手动备份到仓库外：

- `tools/diffusion_grasp/data/`
- `tools/diffusion_grasp/models/`
- `tools/pure_vision_grasp/data/`
- `tools/arm_visual_servo_external/data/`
- `docs/真机/tmp/data/`
- `docs/厂家资料/`
- `generated-images/`、根 `models/` 权重
- `tools/hailo_dfc/`、`tools/pyenv_cv2/`、`build/`、`backup/`

完整路径、大小和打包命令见 [`docs/数据备份清单.md`](docs/数据备份清单.md)。

仓库只保留源码和文档，`.git` 约 50MB 量级；容器拉取不需要下载数据和权重。

## 文档导航

| 文档 | 说明 |
|---|---|
| [项目认知入门](docs/项目认知入门.md) | 从零建立理解（推荐先读） |
| [项目背景与架构](docs/项目背景与架构.md) | 主链路权威说明 |
| [抓取速通指南](docs/抓取速通指南.md) | 经典 GPD 一键抓取 |
| [真机实际步骤](docs/真机/实际步骤.md) | 真机驱动、标定、抓取流程 |
| [架构理解](docs/架构理解/) | 系统 / 数据流 / 时序 / 算法架构图 |
| [数据备份清单](docs/数据备份清单.md) | 未入库数据与权重的备份路径和命令 |
| [加速板](docs/加速板/README.md) | Hailo-10H 部署与端侧蒸馏 |
| [学习抓取](tools/diffusion_grasp/README.md) | ArmPi Ultra 采集、训练、执行 |
| [通用 VLA](tools/general_vla/README.md) | π0.5 / openpi 本地路线 |
| [D435i 相机](docs/D435i/README.md) | 备用相机方案 |
| [相机问题排查](docs/相机问题排查/README.md) | 点云与相机故障诊断 |

完整索引：[docs/README.md](docs/README.md)

## 依赖要求

**经典 GPD / C++**

- PCL 1.9+
- Eigen 3.0+
- OpenCV 3.4+
- CMake 3.10+

**ROS2 真机链路**

- ROS2 Humble
- 光鉴 Aurora930 驱动，或机械臂自带 `peripherals depth_camera.launch.py`

**神经网络后端（经典 GPD 三选一）**

- OpenVINO（Intel CPU/GPU 推荐）
- Caffe（旧方案）
- LeNet（纯 CPU，树莓派默认）

**Python 学习抓取 / VLA**

- Python 3.10 / 3.11
- PyTorch（CUDA 可选）
- 各工作区有独立 `venv` / 依赖脚本，见对应 README

## 编译选项

```bash
# 默认（LeNet）
cmake ..

# OpenVINO（Intel 推荐）
cmake .. -DUSE_OPENVINO=ON

# Caffe
cmake .. -DUSE_CAFFE=ON
```

## 训练经典 GPD 模型

见 [`pytorch/README.md`](pytorch/README.md)。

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

- 原始论文：[Grasp Pose Detection in Point Clouds](http://arxiv.org/abs/1706.09911)
- 原始仓库：[atenpas/gpd](https://github.com/atenpas/gpd)
- ROS 包装：[atenpas/gpd_ros](https://github.com/atenpas/gpd_ros)
- openpi / π0.5：见 `tools/general_vla/third_party/openpi.UPSTREAM.json`

## 许可证

本仓库主代码见 [LICENSE.md](LICENSE.md)。`openvla/`、`tools/archify-main/`、`tools/ian-xiaohei-illustrations-main/`、`tools/general_vla/third_party/` 等 vendored 目录遵循各自上游许可证。
