# 项目结构详解

本文档逐目录、逐文件说明这个仓库里每样东西是干什么的，哪些在真实链路上、哪些是备选或遗留。
文档内容基于 2026-09 的一次完整勘察（含实际编译 + 跑通示例），与代码现状一致。

一句话概括项目：**深度相机采一帧点云 → GPD 算法算出两指夹爪的 6-DOF 抓取位姿 → 交给机械臂执行**。
机械臂控制本身不在这个仓库里。

---

## 一、先搞清楚这条主链路

真正在用的链路只有一条，看懂这条就看懂了项目八成：

```
Aurora930 相机
   │ USB
   ▼
deptrum-ros-driver          ROS2 相机驱动，发布 /aurora/points2
   │ ROS2 topic (PointCloud2)
   ▼
pc2_to_pcd_node             桥接节点，订阅话题存成 .pcd（+同名 .png）
   │ 文件
   ▼
segment_object.py           从点云里分割出物体，算出 workspace 包围盒
   │ 6 个数字，回填进 cfg
   ▼
detect_grasps               GPD 主程序，输出抓取位姿
   │ grasps.csv（相机坐标系！）
   ▼
visualize_grasps.py         渲染 grasp_best.png 供肉眼确认
   │
   ▼
gpd_pose_to_arm.py          手眼标定矩阵换算到机械臂基座坐标系
```

`run_grasp.sh` 就是把上面第 1~5 步串起来的一键脚本。**日常只需要跑它。**

关键认知：`grasps.csv` 里的位姿是**相机坐标系**下的，直接喂给机械臂会抓错位置，
必须先做手眼标定再做坐标变换。这是新人最容易踩的坑。

---

## 二、目录逐个说明

大小是工作区实际占用（不含 `.git`）。

### 算法主体（仓库的核心资产）

| 路径 | 大小 | 说明 |
|------|------|------|
| `src/gpd/` | 380KB | GPD 算法全部实现，见下方细分 |
| `include/gpd/` | 248KB | 对应头文件，对外 API 在 `grasp_detector.h` |
| `CMakeLists.txt` | 16KB | GPD 编译配置，含分类器三选一开关 |

`src/gpd/` 内部按职责分了 5 个子模块，理解顺序建议从上到下：

- **`grasp_detector.cpp`（572 行）** — 总指挥。串起"生成候选 → 抽描述子 → 神经网络打分 → 聚类筛选"整个流程。**想读代码就从这个文件开始。**
- **`candidate/`** — 候选抓取的生成。`hand_search.cpp` 在点云表面撒采样点搜可行夹爪位姿；`antipodal.cpp` 判断对夹可行性（两指能不能夹稳）；`hand.cpp`/`finger_hand.cpp` 是夹爪几何模型；`frame_estimator.cpp` 估局部坐标系。
- **`descriptor/`** — 把每个候选抓取渲染成多通道图像喂给神经网络。`image_15_channels_strategy.cpp` 是当前实际在用的（15 通道），另外 1/3/12 通道是历史遗留的其他方案。
- **`net/`** — 分类器，三种实现对应三种后端：`eigen_classifier.cpp`（纯 CPU，默认，树莓派用这个）、`openvino_classifier.cpp`（Intel 加速，x86 推荐）、`caffe_classifier.cpp`（老方案，基本不用了）。
- **`util/`** — 基础设施。`cloud.cpp`（665 行）管点云加载/预处理/降采样，是除主流程外最值得读的文件；`plot.cpp` 是 PCL 可视化；`config_file.cpp` 解析 `.cfg`。

### 可执行程序入口（`src/` 根下）

| 文件 | 编进构建 | 作用 |
|------|---------|------|
| `detect_grasps.cpp` | 是 | **主程序**，日常只用这个 |
| `label_grasps.cpp` | 是 | 给点云人工标注抓取，为训练造数据 |
| `generate_candidates.cpp` | 是 | 只生成候选不打分，调试用 |
| `cem_detect_grasps.cpp` | 是 | 交叉熵采样变体，实验性 |
| `generate_data.cpp` | 需开关 | 造训练集，要 `-DBUILD_DATA_GENERATION=ON` |
| `detect_grasps_python.cpp` | **否** | Python 绑定尝试，CMakeLists 里没有它，是死代码 |
| `tests/test_grasp_image.cpp` | 是 | 唯一编译的测试 |
| `tests/test_{conv_layer,hdf5,lenet}.cpp` | **否** | CMakeLists 里被注释掉，未编译 |

### 相机桥接

| 路径 | 大小 | 状态 | 说明 |
|------|------|------|------|
| `aurora930_ros2_pcd_bridge/` | 228KB | **主力在用** | ROS2 包，见下方脚本清单 |
| `usb_depth_camera_pcd_bridge/` | 48KB | **骨架，不能用** | 通用 C++ 模板，真实相机适配器直接 throw |
| `deptrum_ws/` | 23MB | 支撑 | ROS2 工作区，21MB 是相机厂商 SDK |

`usb_depth_camera_pcd_bridge` 需要明确认知：它的 `usb_camera_adapter_stub.cpp` 里
`capturePointCloud()` 直接抛 `runtime_error`，只有 Mock 能跑。它是给"将来换非 ROS 相机"
留的模板，**当前没有任何实用价值**。

`deptrum_ws/src/aurora930_ros2_pcd_bridge` 是指向仓库根同名目录的**软链接**（同一 inode），
改一处即两处，colcon 编译的就是这份，不用手动同步。

### 桥接目录里的脚本（按重要性排序）

真正的日常工具都在这里，13 个 Python 脚本 + 1 个 C++ 节点。

**核心链路上的（必须懂）**
- `run_grasp.sh` — 一键抓取流水线，日常入口
- `src/pc2_to_pcd_node.cpp` — 唯一的 C++ 节点，订阅 ROS2 话题存 PCD
- `segment_object.py`（269 行） — 分割物体、算 workspace，`--emit-workspace` 给脚本用
- `visualize_grasps.py`（155 行） — 渲染抓取图，无需 OpenGL

**接机械臂用的**
- `gpd_pose_to_arm.py`（271 行） — 相机系 → 机械臂基座系换算
- `hand_eye_calib_collect.py` / `hand_eye_calib_solve.py` — 手眼标定采数据 + 求解

**调试和提质**
- `interactive_capture.py`（824 行，最大的脚本） / `interactive_capture_headless.py` — 交互式采集
- `multi_frame_fusion.py` — 多帧融合，点云太稀时用
- `diagnose_workspace.py` — workspace 配错时排查
- `compare_pcd_photo.py` — 点云和照片对照，确认采到的是不是目标物体
- `analyze_captures.py` — 批量分析采集质量
- `auto_grasp.py`（419 行） — 早期的自动抓取尝试，功能与 `run_grasp.sh` 重叠
- `recv_pcd_server.py` — 远程收 PCD 的小服务

### 模型、配置、数据

| 路径 | 大小 | 说明 |
|------|------|------|
| `models/openvino/fp16/` | 7MB | OpenVINO 半精度，x86 推荐 |
| `models/lenet/15channels/` | 14MB | LeNet 权重，纯 CPU，默认用这个 |
| `cfg/` | 40KB | 8 个配置文件，见下 |
| `tutorials/krylon.pcd` | 144KB | 示例点云，验证环境是否装好 |
| `gpd_screenshots/` | 496KB | 运行输出落地处（grasps.csv / grasp_best.png） |

`cfg/` 里真正常用的只有两个：`aurora930_params.cfg`（真机）和 `eigen_params.cfg`（跑示例）。
其余 `generate_data.cfg`、`hand_geometry.cfg`、`image_geometry*.cfg` 是造数据和几何参数；
`ros_eigen_params.cfg`、`ros_vino_params.cfg` 是上游 GPD 留下的 ROS1 时代配置，本项目不走这条路。

### 文档、工具、其他

| 路径 | 大小 | 说明 |
|------|------|------|
| `docs/` | 764KB | 全部文档，按主题分子目录 |
| `readme/` | 1.8MB | 上游 README 的配图，纯资源 |
| `pytorch/` | 80KB | 训练自定义模型的脚本（训练是可选路径） |
| `contrib/` | 16KB | 两个坐标变换小工具 |
| `scripts/setup_ws.sh` | 12KB | ROS2 工作区初始化 |

根目录的说明文件各有分工：`README.md` 对外介绍 + 快速开始，`CLAUDE.md` 给 AI 助手的项目背景
（每次会话自动加载），本文件是结构详解，`CLEANUP_SUMMARY.md` 记录历史精简过程，
`CHANGELOG.md` 是上游 GPD 2019 年的变更记录（与本项目无关，保留作溯源）。

`AGENTS.md`、`.github/copilot-instructions.md`、`.clinerules/caveman.md` 三个文件内容完全相同
（md5 一致），都是"caveman 简洁风格"的 AI 指令，分别对应不同工具的读取路径，所以有意重复。

---

## 三、怎么跑起来

### 验证环境（不需要相机）

```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

预期输出 5 个抓取位姿和分数。实测耗时约 2.2 秒（候选生成 0.1s + 描述子 0.44s + 分类 1.66s），
**分类占了七成时间**，想优化性能先看这里。

编译开关三选一：
```bash
cmake ..                      # 默认 Eigen/LeNet，纯 CPU
cmake .. -DUSE_OPENVINO=ON    # Intel 加速
cmake .. -DUSE_CAFFE=ON       # 老方案
```

### 真机抓取

```bash
# 终端 1：相机驱动，保持运行
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 终端 2：一键抓取
cd aurora930_ros2_pcd_bridge && ./run_grasp.sh
```

---

## 四、坑点清单

这几个都是非显然的，踩过才知道：

1. **PCD 的 stride 不固定**。Aurora930 存出的 PCD 每点可能是 12 字节（无 padding）或 16 字节，
   取决于 PCL 版本。读 PCD 的 Python 脚本必须按 `stride = len(raw) // npts` 推算，
   硬编码 16 会 reshape 报错。现有脚本都已按此实现。

2. **抓取位姿是相机坐标系**。前面强调过，接机械臂前必须手眼标定 + 坐标变换。

3. **workspace 有 3 处要一致**：`cfg/aurora930_params.cfg` 的 `workspace` 和 `workspace_grasps`
   两行，加 `visualize_grasps.py` 顶部的 `WORKSPACE` 元组。`run_grasp.sh` 会自动同步这三处，
   手动改容易漏。

4. **树莓派不能直接用默认编译参数**。`CMakeLists.txt` 已按架构分支处理
   （x86 用 `-march=native -mavx2`，ARM 用 `-mcpu=native`），但仍建议 ARM 上走 Eigen/LeNet 而非 OpenVINO。

5. **`.git` 比工作区大**。工作区 110MB，`.git` 210MB，因为历史里躺着已删除的大模型文件
   （多个 14MB 的 caffemodel / openvino bin）。日常无影响，只在 clone 时慢。

---

## 五、可以精简的地方

按"确定无用 → 需要你判断"排序。前两项我可以直接做，后面的需要你拍板。

**确定无用，建议删**
- `src/detect_grasps_python.cpp` — 未接入构建的死代码
- `src/tests/test_{conv_layer,hdf5,lenet}.cpp` — CMakeLists 里被注释掉，未编译
- `cfg/ros_eigen_params.cfg`、`cfg/ros_vino_params.cfg` — 上游 ROS1 遗留，本项目不用

**要你判断**
- `usb_depth_camera_pcd_bridge/`（48KB） — 纯骨架不能用。留着是"将来换相机"的模板，
  但真换相机时大概率会重写。你觉得还有参考价值吗？
- `auto_grasp.py`（419 行） — 功能与 `run_grasp.sh` 重叠，是早期版本。确认弃用就能删。
- `src/gpd/descriptor/image_{1,3,12}_channels_strategy.cpp` — 只有 15 通道在用，
  但删了会动 CMakeLists 和上游兼容性，**不建议动**，列出来只是让你知道它们不在链路上。
- `readme/`（1.8MB） — 上游配图。如果不打算对外展示这个 README，是仓库里最大的可省资源。
- `models/lenet/`（14MB）或 `models/openvino/`（7MB） — 你实际只用一种后端，
  另一种的权重可以不进仓库。但留着方便换机器，看你取舍。

**能大幅瘦身但有风险**
- 用 `git filter-repo` 重写历史清掉那些 14MB 大模型，`.git` 能从 210MB 降到 30MB 左右。
  代价是所有 commit hash 变化，已推送的远程需要强推，其他人的克隆全部失效。
  **你单人开发的话可行，但这是不可逆操作，要做我会先跟你确认。**

---

## 六、下一步走向

基于代码现状，我看到的三个方向：

**方向一：把最后一公里接通（优先级最高）**
现在链路到 `grasps.csv` 就断了，`gpd_pose_to_arm.py` 和手眼标定脚本都在，
但从"算出位姿"到"机械臂真的抓起来"这一步还是手工的。
`docs/真机/夹取成功的案例1.md` 说明已经成功过，但没有固化成一条命令。
可以把 `run_grasp.sh` 延伸到直接输出机械臂指令。

**方向二：点云质量**
`docs/点云质量提升/` 和 `docs/相机问题排查/` 里记录了点数退化问题，
`multi_frame_fusion.py` 是应对手段但没进主流程。
如果抓取成功率上不去，瓶颈大概率在这里而不是算法。

**方向三：性能**
实测分类占总耗时 70%。x86 上切 OpenVINO 是最直接的收益；
树莓派上则要考虑降低 `num_samples` 或裁剪候选数量。

---

## 七、读代码路线图

想彻底搞懂算法，建议这个顺序：

1. `src/detect_grasps.cpp` — 看主程序怎么调用，最短的入口
2. `include/gpd/grasp_detector.h` — 看对外 API 长什么样
3. `src/gpd/grasp_detector.cpp` — 看完整流程编排（572 行，核心）
4. `src/gpd/util/cloud.cpp` — 看点云怎么预处理（665 行）
5. `src/gpd/candidate/hand_search.cpp` — 看候选怎么搜出来
6. `src/gpd/descriptor/image_15_channels_strategy.cpp` — 看怎么变成网络输入
7. `src/gpd/net/eigen_classifier.cpp` — 看怎么打分

配合 `docs/项目背景与架构.md` 和 `docs/项目解读与复用指南.md` 一起看。
