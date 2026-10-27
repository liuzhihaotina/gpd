# 本机与外部可用资源清单

日期：2026-10-27
状态：`INVENTORY`。只记录资源与可选开源实现，不构成真机运动、部署、云端接控制面的授权。

事实来源分级：

- `LOCAL_MEASURED`：本机命令实测（2026-10-27 23:0x）。
- `LOCAL_DOC`：仓库内既有文档/脚本记载，本次未重新上机核对。
- `USER_STATED`：用户口述，未实测。
- `GITHUB_API`：GitHub API 2026-10-27 查询（star / 最近 push / license）。

## 1. 本机开发机（LOCAL_MEASURED）

| 项 | 值 | 备注 |
|---|---|---|
| CPU | Intel i5-8265U，8 线程，1.6 GHz base | 笔记本级 |
| RAM | 7.5 GB，可用约 2.3 GB | A1 采集运行中测得 |
| GPU | 无（无 `nvidia-smi`） | |
| 磁盘 | `/ws` 916 GB，可用 842 GB | |
| Python 包 | torch 2.13.0+cu130（CUDA 不可用）、numpy 2.2.6、transformers 5.15.1 | |
| 缺包 | torchvision、mujoco、pybullet、gymnasium、open3d、lerobot | pip 可达 |
| 已知故障 | `import cv2` 失败（numpy ABI 冲突） | |
| 工具 | `ssh`、`sshpass`；`~/.ssh/id_ed25519` 已有 | 无 `ping`/`ip` 命令 |
| 机械臂 SSH | `pi@192.168.43.185`（`/ws/docs/真机/tmp/commands/.env`） | 已实测可用：A1 采集与伺服闭环全程走这条（32 次动作、4 次闭环） |
| ROS 可见性 | 本机 `ROS_DOMAIN_ID=100` 可看到机械臂话题 | 机械臂侧话题经 DDS 直达本机 |

## 2. 机械臂侧（LOCAL_DOC）

| 项 | 值 | 来源 |
|---|---|---|
| 平台 | ArmPi Ultra，总线舵机 ID1–ID6（ID1 夹爪、ID2 腕转、ID3–6 控制轴） | `docs/真机/`、`move_dataset.py` |
| 运行环境 | 宿主 8 GB；Docker 容器 `ArmPiUltra`，`docker exec -i -u ubuntu`；容器内 zsh | `docs/真机/` |
| 中间件 | ROS 2 Humble，`ROS_DOMAIN_ID=100` | `docs/真机/` |
| 控制入口 | `/servo_controller` → `ros_robot_controller` → `/dev/rrc`（串口独占） | `a6_...spec` |
| 腕部相机 | Aurora 930 RGB-D，640×400 | 方案文档 §1.4 |
| 外部相机 | D435i（侧视，无可用高精度外参）**当前未连接**：本机与 Pi 均无 Intel USB 设备，侧视校验暂不可用 | 2026-10-27 23:4x 实测 |
| 动作节拍 | 闭环回读中位 10.2 s/step（58 次）；A1 归档模式实测 30–36 s/次 | 方案文档 §1.2、`a1_probe_20261027/run.jsonl` |
| 最小有效步 | **实测约 3 pulse**：2 pulse 命令不动（真机 `hw_arrival_timeout` 证据），8–11 pulse 有响应。控制层 `min_effective_pulse=3` | `data/hardware_servo_20261027/findings.md` |
| 已有数据 | `visual_move_*` 225 条，其中 A1 采集 85 条；A1 已完成（34 次动作、37 条可用单轴样本） | `data/a1_probe_20261027/` |

## 3. 外部资源（USER_STATED）

| 项 | 内容 |
|---|---|
| 云 GPU | 可租，显卡不限量（"GPU 管够"） |
| 连通性 | 本机 SSH 连远程服务器，并开反向隧道；远程服务器可经隧道访问本机同一局域网内的机械臂容器 |

### 3.1 拓扑

```text
  云 GPU 服务器                       本机开发机                      局域网
 ┌──────────────┐  ssh -R (本机发起)  ┌──────────────┐   LAN    ┌────────────────────────┐
 │ 训练 / 推理   │ ◀─────────────────▶ │ i5, 无 GPU   │ ◀──────▶ │ 机械臂宿主 192.168.1.119 │
 │ localhost:端口│  隧道转发到 LAN     │ 发起并维持隧道 │          │ └ 容器 ArmPiUltra (ROS2) │
 └──────────────┘                     └──────────────┘          └────────────────────────┘
```

典型形态（示意，端口自定）：

```bash
# 本机执行：云端 localhost:2222 → 机械臂 22
ssh -N -R 2222:192.168.1.119:22 user@cloud
# 云端执行
ssh -p 2222 pi@localhost
```

### 3.2 隧道带来的新能力与未测项

| 能力 | 说明 |
|---|---|
| 云端拉数据 | 归档 / episode 可直接从机械臂或本机同步到云，不经手工上传 |
| 云端在线推理 | 机械臂/本机采图 → 隧道 → 云 GPU 推理 → 结果回传，本机不再受 CPU 限制 |
| 云端闭环策略 | 云端策略经隧道调用机械臂侧入口，构成远程闭环 |

| 未测项 | 为什么要测 |
|---|---|
| 隧道 RTT 与抖动 | 决定推理能否放进控制环；当前 10 s/step 节拍下影响小，节拍优化后（目标 ≤1 s）会成为瓶颈 |
| 单帧传输耗时 | 640×400 RGB 原始约 768 KB，JPEG 约数十 KB |
| 断线行为 | 隧道断开时机械臂侧须停在安全状态，不能停在半个动作 |
| ~~机械臂 SSH 可达性~~ | 已测通（`pi@192.168.43.185`），A1 与闭环全程使用 |

### 3.3 边界（与既有方案的差异，待用户决定）

既有方案 `pure_vision_rl_feasibility_20261027.md` §1.5 写明「云上只做离线与仿真，不把云机接 `/servo_controller`」。
反向隧道使云端在**技术上**能触达控制面，但不改变授权口径。若要云端直接发动作，需另行确认：

1. 云端是否只调用既有、带安全约束的入口（如 `capture_around_move.py`、`a1_probe.py` 同类），不裸发 `/servo_controller`。
2. 本机侧的停止开关（stop file / 断隧道）是否等价于真机急停。
3. 机械臂 SSH 凭据不落云端磁盘（用隧道 + 本机 agent forwarding 或一次性 key）。

## 4. 可参考开源实现

GPU 与隧道到位后，范围从「本机 CPU 能跑的经典伺服」扩展到「需 GPU 训练/推理的视觉基础模型与策略学习」。
star / push 日期为 `GITHUB_API` 2026-10-27 查询值。

### 4.1 视觉伺服与雅可比估计（CPU 可跑）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [lagadic/visp](https://github.com/lagadic/visp) | 935 | 2026-10-26 | GPL-2.0 | IBVS/PBVS 成熟 C++ 库 |
| [petercorke/robotics-toolbox-python](https://github.com/petercorke/robotics-toolbox-python) | 3554 | 2026-10-25 | — | Python 运动学 + IBVS 示例 |
| [petercorke/machinevision-toolbox-python](https://github.com/petercorke/machinevision-toolbox-python) | 224 | 2026-10-22 | — | 相机模型 / 特征 |
| [AI-SPARC/uncalibrated-visual-servoing](https://github.com/AI-SPARC/uncalibrated-visual-servoing) | 18 | 2025-03-28 | — | RMCKF：非高斯噪声下 Kalman 估雅可比 |
| [ualberta-robotics/uncalibrated_visual_servoing](https://github.com/ualberta-robotics/uncalibrated_visual_servoing) | 7 | 2019-07-02 | — | 无标定 IBVS（C++） |
| [cjiang2/planar_arm](https://github.com/cjiang2/planar_arm) | 3 | 2021-12-28 | — | 3-DOF 无标定伺服仿真 |

论文：DIJE [2507.00446](https://arxiv.org/abs/2507.00446)（光流 + 简化 Kalman 逐像素估雅可比）、
[2106.06083](https://arxiv.org/abs/2106.06083)（神经网络雅可比）、
[2001.05650](https://arxiv.org/abs/2001.05650)（RGB-D 近距失效后切 IBVS 完成抓取）、
[2211.11209](https://arxiv.org/abs/2211.11209)（MFAC 无标定 IBVS）。

### 4.2 单目深度 / 3D 重建（GPU 推理，替代点云）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [DepthAnything/Depth-Anything-V2](https://github.com/DepthAnything/Depth-Anything-V2) | 9040 | 2026-03-24 | Apache-2.0 | 相对 / 米制单目深度 |
| [ByteDance-Seed/Depth-Anything-3](https://github.com/ByteDance-Seed/Depth-Anything-3) | 6582 | 2026-07-27 | Apache-2.0 | 多视图几何 + 深度 |
| [apple-aiml-research/ml-depth-pro](https://github.com/apple-aiml-research/ml-depth-pro) | 5767 | 2026-09-11 | 自定义 | 零样本米制深度 + 焦距估计 |
| [YvanYin/Metric3D](https://github.com/YvanYin/Metric3D) | 2337 | 2025-03-13 | BSD-2 | 米制深度 + 法向 |
| [microsoft/MoGe](https://github.com/microsoft/MoGe) | 3101 | 2026-10-24 | 自定义 | 单目点图 + 相机参数 |
| [facebookresearch/vggt](https://github.com/facebookresearch/vggt) | 14570 | 2026-05-19 | 自定义 | 前馈多视图位姿 + 深度 |
| [naver/mast3r](https://github.com/naver/mast3r) | 3143 | 2025-06-30 | 自定义 | 双视图匹配与米制重建 |

论文：MOMA [2506.17110](https://arxiv.org/abs/2506.17110)（单目深度 + 一次稀疏点对齐得米制）、MG-Grasp [2603.16270](https://arxiv.org/abs/2603.16270)。

### 4.3 分割 / 检测 / 跟踪 / 位姿（GPU 推理，替代红块阈值）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [facebookresearch/sam2](https://github.com/facebookresearch/sam2) | 20066 | 2026-05-30 | Apache-2.0 | 图像 / 视频分割与跟踪 |
| [IDEA-Research/Grounded-SAM-2](https://github.com/IDEA-Research/Grounded-SAM-2) | 3798 | 2025-11-11 | Apache-2.0 | 文本提示检测 + 分割 |
| [IDEA-Research/GroundingDINO](https://github.com/IDEA-Research/GroundingDINO) | 10710 | 2024-08-12 | Apache-2.0 | 开放词汇检测 |
| [ultralytics/ultralytics](https://github.com/ultralytics/ultralytics) | 62910 | 2026-10-27 | **AGPL-3.0** | YOLO 检测 / 分割，可导出 CPU |
| [facebookresearch/co-tracker](https://github.com/facebookresearch/co-tracker) | 5173 | 2026-03-03 | 自定义 | 稠密点跟踪 |
| [google-deepmind/tapnet](https://github.com/google-deepmind/tapnet) | 2241 | 2026-09-15 | Apache-2.0 | TAPIR / BootsTAP 点跟踪 |
| [princeton-vl/RAFT](https://github.com/princeton-vl/RAFT) | 4118 | 2025-08-24 | BSD-3 | 光流（FlowControl / DIJE 类伺服的输入） |
| [facebookresearch/dinov2](https://github.com/facebookresearch/dinov2) | 13482 | 2026-10-06 | Apache-2.0 | 通用视觉特征 |
| [NVlabs/FoundationPose](https://github.com/NVlabs/FoundationPose) | 3659 | 2026-04-29 | NVIDIA 非商用 | 已知模型 6D 位姿估计与跟踪 |

论文：FlowControl [2007.00291](https://arxiv.org/abs/2007.00291)、KOVIS [2007.13960](https://arxiv.org/abs/2007.13960)、
textureless keypoint EKF 伺服 [2602.06834](https://arxiv.org/abs/2602.06834)。

### 4.4 抓取检测（GPU 训练 / 推理）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [skumra/robotic-grasping](https://github.com/skumra/robotic-grasping) | 680 | 2021-11-09 | — | GR-ConvNet，RGB / RGB-D 平面抓取 |
| [dougsm/ggcnn](https://github.com/dougsm/ggcnn) | 630 | 2020-07-21 | BSD-3 | 轻量闭环平面抓取 |
| [NVlabs/contact_graspnet](https://github.com/NVlabs/contact_graspnet) | 542 | 2024-11-21 | NVIDIA | 6-DoF，需点云 |
| [graspnet/anygrasp_sdk](https://github.com/graspnet/anygrasp_sdk) | 1042 | 2026-07-13 | 需申请 license | 6-DoF，需点云 |

论文：Iterative Grasp Pose Refinement [2608.17628](https://arxiv.org/abs/2608.17628)、RGBSQGrasp [2503.02387](https://arxiv.org/abs/2503.02387)。

### 4.5 模仿学习 / 策略 / VLA（GPU 训练）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [huggingface/lerobot](https://github.com/huggingface/lerobot) | 28526 | 2026-10-27 | Apache-2.0 | 数据格式 + ACT / Diffusion / SmolVLA / HIL-SERL 训练与部署 |
| [huggingface/gym-hil](https://github.com/huggingface/gym-hil) | 238 | 2026-09-24 | Apache-2.0 | LeRobot 人在环 RL 环境 |
| [tonyzhaozh/act](https://github.com/tonyzhaozh/act) | 2299 | 2024-07-23 | MIT | ACT 原始实现 |
| [real-stanford/diffusion_policy](https://github.com/real-stanford/diffusion_policy) | 4690 | 2024-12-24 | MIT | Diffusion Policy |
| [ARISE-Initiative/robomimic](https://github.com/ARISE-Initiative/robomimic) | 1592 | 2026-08-09 | MIT | 离线 BC / 离线 RL 基线 |
| [Physical-Intelligence/openpi](https://github.com/Physical-Intelligence/openpi) | 14428 | 2026-08-24 | Apache-2.0 | π0 / π0.5 VLA 微调；自带 client-server 远程推理 |
| [openvla/openvla](https://github.com/openvla/openvla) | 7224 | 2025-03-23 | MIT | OpenVLA 7B 微调 |
| [octo-models/octo](https://github.com/octo-models/octo) | 1810 | 2024-07-31 | MIT | 通用策略 |
| [NVIDIA/Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T) | 8279 | 2026-10-22 | Apache-2.0 | GR00T N 系列 VLA |
| [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | 7900 | 2026-10-06 | Apache-2.0 | 同级低成本总线舵机臂，LeRobot 官方硬件，可对照接入方式 |
| [wuphilipp/gello_software](https://github.com/wuphilipp/gello_software) | 561 | 2026-09-14 | MIT | 低成本遥操作采集示范 |

### 4.6 真机 RL（GPU 训练 + 真机在环）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [rail-berkeley/hil-serl](https://github.com/rail-berkeley/hil-serl) | 1564 | 2025-10-27 | Apache-2.0 | 人在环真机 RL；actor / learner 分离，learner 可在远端 GPU |
| [rail-berkeley/serl](https://github.com/rail-berkeley/serl) | 865 | 2025-10-27 | Apache-2.0 | SERL 样本高效真机 RL |
| [nicklashansen/tdmpc2](https://github.com/nicklashansen/tdmpc2) | 990 | 2026-10-20 | MIT | 模型式 RL |

论文：AutoSERL [2607.01651](https://arxiv.org/abs/2607.01651)、SiLRI [2512.24288](https://arxiv.org/abs/2512.24288)、
Res-HIL [2609.30023](https://arxiv.org/abs/2609.30023)、NeuralActuator [2607.11734](https://arxiv.org/abs/2607.11734)（从电机反馈学执行器模型）。

### 4.7 仿真（GPU）

| 项目 | ⭐ | 最近 push | License | 用途 |
|---|---:|---|---|---|
| [google-deepmind/mujoco_playground](https://github.com/google-deepmind/mujoco_playground) | 2264 | 2026-10-27 | Apache-2.0 | MJX GPU 并行 + 视觉 RL |
| [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) | 4273 | 2026-10-23 | 各模型自带 | 机器人模型库 |
| [mani-skill/ManiSkill](https://github.com/mani-skill/ManiSkill) | 3470 | 2026-08-04 | Apache-2.0 | GPU 并行渲染 + 操作任务 |
| [isaac-sim/IsaacLab](https://github.com/isaac-sim/IsaacLab) | 8496 | 2026-10-27 | 自定义（见仓库） | Isaac Sim RL 框架 |
| [Genesis-Embodied-AI/genesis-world](https://github.com/Genesis-Embodied-AI/genesis-world) | 30131 | 2026-10-27 | Apache-2.0 | 通用物理仿真 |
| [ARISE-Initiative/robosuite](https://github.com/ARISE-Initiative/robosuite) | 2685 | 2026-07-11 | 自定义 | MuJoCo 操作基准 |

仿真前置（LOCAL_DOC）：仓库内 URDF 无 STL mesh，需 primitive 重建碰撞体；10-pulse 量化、回差、到位延迟需从真机数据辨识。

## 5. License 注意

- `ultralytics` 为 AGPL-3.0，网络服务形式提供亦触发开源义务。
- `FoundationPose`、`contact_graspnet` 为 NVIDIA 非商用条款；`anygrasp_sdk` 需申请 license。
- `vggt`、`mast3r`、`MoGe`、`ml-depth-pro`、`co-tracker` 为自定义 license，商用前逐个核对。
