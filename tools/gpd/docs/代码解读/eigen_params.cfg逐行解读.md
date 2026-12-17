# `eigen_params.cfg` 逐行解读

- 配置文件：[cfg/eigen_params.cfg](../../cfg/eigen_params.cfg)
- 主要读取者：[src/gpd/grasp_detector.cpp](../../src/gpd/grasp_detector.cpp)
- 命令行入口：[src/detect_grasps.cpp](../../src/detect_grasps.cpp)
- 配置解析器：[src/gpd/util/config_file.cpp](../../src/gpd/util/config_file.cpp)
- 解析器声明解读：[config_file.h 逐行解读](./config_file.h逐行解读.md)
- 解析器实现解读：[config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)
- 夹爪几何配置解读：[hand_geometry.cfg 逐行解读](./hand_geometry.cfg逐行解读.md)
- 主流程解读：[grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)
- 点云容器头文件解读：[cloud.h 逐行解读](./cloud.h逐行解读.md)
- 点云容器实现解读：[cloud.cpp 逐行解读](./cloud.cpp逐行解读.md)

> 行号按当前 `cfg/eigen_params.cfg` 记录。配置文件后续调整后，优先按配置键定位。

## 1. 文件用途

`cfg/eigen_params.cfg` 是使用 Eigen/LeNet 分类器运行 GPD 时的一组完整参数。它控制：

```text
依赖文件路径
  -> 点云预处理
  -> 抓取候选生成
  -> 候选过滤
  -> 分类器评分
  -> 聚类与结果选择
  -> 可视化
```

典型调用：

```bash
cd build
./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

配置中的 `../cfg/...` 和 `../models/...` 直接交给文件读写代码。它们相对于**程序当前工作目录**解析，不是相对于 `eigen_params.cfg` 所在目录解析。因此仓库现有路径通常要求从 `build/` 运行。

## 2. 配置语法

配置解析器 `util::ConfigFile` 使用简单的 `key = value` 格式。

```cfg
key = value
```

解析规则：

- `#` 后内容被删除，作为注释。
- 空行和只有空格的行被跳过。
- 键和值由第一个 `=` 分隔。
- 键名必须唯一；重复键会打印错误，先出现的值保留。
- 布尔值按 C++ 流读取，本文件统一使用 `0` 和 `1`：`0` 为关闭，`1` 为开启。
- 向量使用空格分隔，例如 `1 0 0`。
- 解析器不检查向量长度；`workspace` 应提供 6 个数，`direction` 和 `camera_position` 应提供 3 个数。
- 未出现的键由读取方提供默认值。

解析声明：`include/gpd/util/config_file.h`。
解析实现：`src/gpd/util/config_file.cpp`。

进一步阅读：

- [config_file.h 逐行解读](./config_file.h逐行解读.md)：类接口、模板类型转换、成员状态。
- [config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)：注释清理、格式检查、键值抽取和向量转换。

## 3. 第 1～8 行：依赖文件路径

### 3.1 第 1 行：夹爪几何说明

```cfg
# Path to config file for robot hand geometry
```

这是注释。说明下一行指向夹爪几何配置文件。解析器删除 `#` 后内容，不把此行存入键值表。

### 3.2 第 2 行：夹爪几何文件

```cfg
hand_geometry_filename = ../cfg/hand_geometry.cfg
```

作用：指定夹爪尺寸配置。

读取位置：

```cpp
std::string hand_geometry_filename =
    config_file.getValueOfKeyAsString("hand_geometry_filename", "");
candidate::HandGeometry hand_geom(hand_geometry_filename);
```

对应源码：`src/gpd/grasp_detector.cpp` 第 13～18 行。

目标文件 `cfg/hand_geometry.cfg` 当前定义：

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `finger_width` | `0.01` | 单根手指宽度，1 cm |
| `hand_outer_diameter` | `0.12` | 夹爪外宽，12 cm |
| `hand_depth` | `0.06` | 手指深度，6 cm |
| `hand_height` | `0.02` | 夹爪半高度，2 cm；完整高度为 4 cm |
| `init_bite` | `0.01` | 初始咬入深度，1 cm |

夹爪尺寸方向示意：

![夹爪几何参数与方向示意图](../assets/gripper_geometry_parameters_gpt-image-2.png)

图中三个局部方向互相正交：

- `approach`：夹爪接近物体、手指伸入物体的方向。`hand_depth = 0.06 m` 是手指沿此方向的长度。
- `binormal`：两根手指开合的方向。`hand_outer_diameter = 0.12 m` 是夹爪两侧外缘间宽度；`finger_width = 0.01 m` 是单根手指沿此方向的厚度。
- `axis`：夹爪上下高度方向。源码注释规定 `hand_height` 是中心到上下边界的距离，即半高度；`hand_height = 0.02 m` 对应完整高度 `2 × 0.02 = 0.04 m`。

`init_bite = 0.01 m` 不是夹爪尺寸，而是抓取候选至少需要让手指覆盖/咬入物体的深度。代码通常在 `init_bite` 到 `hand_depth` 范围内评估手指位置。

这些尺寸参与候选生成、碰撞/可行性判断、点云裁剪和夹爪绘图。换真实夹爪时，应优先修改 `hand_geometry.cfg`，不是把尺寸直接塞进本文件。

特殊值：源码允许把该项设为 `0`，此时会从主配置文件本身读取夹爪几何参数。

完整参数说明：[hand_geometry.cfg 逐行解读](./hand_geometry.cfg逐行解读.md)。

### 3.3 第 3 行：空行

空行只用于分隔配置区块，解析器跳过。

### 3.4 第 4 行：抓取图像几何说明

```cfg
# Path to config file for volume and image geometry
```

说明下一行指向抓取描述图像的几何配置。

### 3.5 第 5 行：图像几何文件

```cfg
image_geometry_filename = ../cfg/image_geometry_15channels.cfg
```

作用：指定候选抓取如何转换为分类器输入图像。

读取位置：`src/gpd/grasp_detector.cpp` 第 121～126 行。

目标文件当前定义：

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `volume_width` | `0.10` | 抓取局部体积宽度，10 cm |
| `volume_depth` | `0.06` | 局部体积深度，6 cm |
| `volume_height` | `0.02` | 局部体积高度，2 cm |
| `image_size` | `60` | 输出图像为 60×60 |
| `image_num_channels` | `15` | 输出 15 通道图像 |

这里必须和所用网络权重匹配。当前 Eigen 分类器源码固定输入为 `60 × 60 × 15`，所以不能只改图像通道数而不更换网络结构与权重。

特殊值：设为 `0` 时，从主配置文件本身读取图像几何参数。

### 3.6 第 6 行：空行

用于区块分隔，无运行时作用。

### 3.7 第 7 行：网络参数目录说明

```cfg
# Path to directory that contains neural network parameters
```

说明下一行不是单个权重文件，而是 Eigen LeNet 参数目录。

### 3.8 第 8 行：Eigen 网络权重目录

```cfg
weights_file = ../models/lenet/15channels/params/
```

作用：指定 Eigen 分类器读取卷积层和全连接层二进制参数的目录。

`EigenClassifier` 会在该字符串后直接拼接：

```text
conv1_weights.bin
conv1_biases.bin
conv2_weights.bin
conv2_biases.bin
ip1_weights.bin
ip1_biases.bin
ip2_weights.bin
ip2_biases.bin
```

因此末尾 `/` 有实际作用，不能随意删除。

读取链路：

```text
GraspDetector
  -> Classifier::create(model_file, weights_file, ...)
  -> EigenClassifier(...)
  -> readBinaryFileIntoVector(weights_file + 文件名)
```

对应源码：

- `src/gpd/grasp_detector.cpp` 第 129～145 行
- `src/gpd/net/classifier.cpp`
- `src/gpd/net/eigen_classifier.cpp`

本文件没有 `model_file`，其默认值为空字符串；`weights_file` 非空仍会创建分类器。未启用 OpenVINO、Caffe 或 OpenCV 分类后端时，`Classifier::create()` 默认创建 `EigenClassifier`，而 Eigen 后端不使用 `model_file`。

## 4. 第 9～21 行：点云预处理

### 4.1 第 9 行：空行

分隔路径区和预处理区。

### 4.2 第 10～15 行：预处理注释

```cfg
# Preprocessing of point cloud
#   voxelize: if the cloud gets voxelized/downsampled
#   remove_outliers: if statistical outliers are removed from the cloud (used to remove noise)
#   workspace: workspace of the robot (dimensions of a cube centered at origin of point cloud)
#   camera_position: position of the camera from which the cloud was taken
#   sample_above_plane: only draws samples which do not belong to the table plane
```

这些行只解释后续键。当前预处理真实顺序来自 `CandidatesGenerator::preprocessPointCloud()`：

```text
removeNans
  -> filterWorkspace
  -> 可选 voxelizeCloud
  -> calculateNormals
  -> 可选 refineNormals
  -> 可选 sampleAbovePlane
  -> subsample
```

注意：注释把 `workspace` 称为“以原点为中心的立方体”，但实现实际接受六个独立边界，所以它可以是长方体，也不强制以原点为中心。

### 4.3 第 16 行：启用体素降采样

```cfg
voxelize = 1
```

`1` 表示开启。预处理时调用：

```cpp
if (params_.voxelize_) {
  cloud.voxelizeCloud(params_.voxel_size_);
}
```

作用：把落在同一体素内的点合并，降低点数、噪声和后续计算量。

读取位置：`src/gpd/grasp_detector.cpp` 第 56～57 行。
执行位置：`src/gpd/candidate/candidates_generator.cpp`。

权衡：

- 开启：通常更快、更稳定。
- 体素过大：薄物体、小物体和边缘细节可能消失。
- 关闭：保留原始分辨率，但法向估计和候选搜索更慢。

### 4.4 第 17 行：体素尺寸

```cfg
voxel_size = 0.003
```

单位通常为米，即 `0.003 m = 3 mm`。只有 `voxelize = 1` 时参与 `voxelizeCloud()`。

读取位置：`src/gpd/grasp_detector.cpp` 第 58～59 行。

经验影响：

- 减小：保留更多几何细节，点数和耗时增加。
- 增大：点云更稀疏、运行更快，但抓取边界精度下降。
- 参数单位必须和点云坐标单位一致；GPD 配置通常假定点云以米为单位。

### 4.5 第 18 行：离群点开关

```cfg
remove_outliers = 0
```

配置含义：`0` 表示不删除统计离群点。

读取位置：`src/gpd/grasp_detector.cpp` 第 52～53 行，保存为 `remove_statistical_outliers_`。

**当前源码真实行为：** `CandidatesGenerator::preprocessPointCloud()` 没有读取 `remove_statistical_outliers_`，也没有调用统计离群点滤波。因此即使改成 `1`，当前主检测预处理流程也不会执行该功能。该参数目前只被读取和打印。

若需要确认，查看：

- 声明：`include/gpd/candidate/candidates_generator.h`
- 赋值：`src/gpd/grasp_detector.cpp`
- 预处理实现：`src/gpd/candidate/candidates_generator.cpp`

### 4.6 第 19 行：点云工作空间

```cfg
workspace = -1.0 1.0 -1.0 1.0 -1.0 1.0
```

六个值依次表示：

```text
xmin xmax ymin ymax zmin zmax
```

当前范围：

- X：`[-1.0, 1.0]`
- Y：`[-1.0, 1.0]`
- Z：`[-1.0, 1.0]`

若单位为米，就是每轴跨度 2 m。预处理很早就调用 `cloud.filterWorkspace(params_.workspace_)`，范围外点会在体素化、法向估计和候选采样前被裁掉。

读取位置：`src/gpd/grasp_detector.cpp` 第 64～65 行。
执行位置：`src/gpd/candidate/candidates_generator.cpp`。

这是实际相机场景最重要的参数之一：

- 太大：墙面、地面、桌面和背景参与候选生成，速度慢且误抓增加。
- 太小：目标物体被裁掉，后续没有有效抓取。
- 不要求以原点为中心，可写成目标物体实际包围盒。

### 4.7 第 20 行：相机位置

```cfg
camera_position = 0 0 0
```

三个值表示相机在点云坐标系中的位置：`x y z`。当前值表示相机位于点云坐标系原点。

该键不是由 `GraspDetector` 构造函数读取，而是由命令行入口 `src/detect_grasps.cpp` 读取：

```cpp
std::vector<double> camera_position =
    config_file.getValueOfKeyAsStdVectorDouble("camera_position",
                                               "0.0 0.0 0.0");
Eigen::Matrix3Xd view_points(3, 1);
view_points << camera_position[0], camera_position[1], camera_position[2];
util::Cloud cloud(pcd_filename, view_points);
```

用途：设置 `Cloud` 的相机视点，帮助法向朝向相机。相机位置错误可能导致法向翻转和抓取接近方向异常。

注意：

- 这是相机在**当前点云坐标系**中的位置，不是像素坐标。
- 如果点云本来就在相机坐标系中，原点通常合理。
- 如果点云已转换到机器人基座坐标系，应填相机在基座坐标系中的平移位置。
- 多相机输入不能只靠本行描述，需在 `util::Cloud` 中提供多个视点及点来源。

### 4.8 第 21 行：只在平面上方采样

```cfg
sample_above_plane = 0
```

`0` 表示关闭。开启后，预处理会调用：

```cpp
cloud.sampleAbovePlane();
```

它不是简单删除整个平面，而是调整候选采样，使样本不属于检测到的支撑平面。适合桌面抓取，但依赖平面估计可靠。

读取位置：`src/gpd/grasp_detector.cpp` 第 54～55 行。
执行位置：`src/gpd/candidate/candidates_generator.cpp`。

## 5. 文件中省略的预处理参数

`GraspDetector` 还会读取两个本文件未显式写出的键，因此使用源码默认值：

| 键 | 当前生效值 | 源码默认 | 作用 |
|---|---:|---:|---|
| `normals_radius` | `0.03` | `0.03` | 法向估计邻域半径，通常 3 cm |
| `refine_normals_k` | `0` | `0` | 法向细化邻居数；0 表示关闭 |

读取位置：`src/gpd/grasp_detector.cpp` 第 60～63 行。

如果要调法向质量，可在本文件预处理区显式添加：

```cfg
normals_radius = 0.03
refine_normals_k = 0
```

## 6. 第 22～42 行：抓取候选生成

### 6.1 第 22 行：空行

分隔预处理和候选生成区。

### 6.2 第 23～33 行：候选生成注释

```cfg
# Grasp candidate generation
#   num_samples: number of samples to be drawn from the point cloud
#   num_threads: number of CPU threads to be used
#   nn_radius: neighborhood search radius for the local reference frame estimation
#   num_orientations: number of robot hand orientations to evaluate
#   num_finger_placements: number of finger placements to evaluate
#   hand_axes: axes about which the point neighborhood gets rotated (0: approach, 1: binormal, 2: axis)
#              (see https://raw.githubusercontent.com/atenpas/gpd2/master/readme/hand_frame.png)
#   deepen_hand: if the hand is pushed forward onto the object
#   friction_coeff: angle of friction cone in degrees
#   min_viable: minimum number of points required on each side to be antipodal
```

这些注释描述 `HandSearch::Parameters`。候选生成逻辑位于：

- `include/gpd/candidate/hand_search.h`
- `src/gpd/candidate/hand_search.cpp`
- `include/gpd/candidate/hand_set.h`
- `src/gpd/candidate/hand_set.cpp`
- `src/gpd/candidate/antipodal.cpp`

### 6.3 第 34 行：采样点数量

```cfg
num_samples = 30
```

预处理最终调用 `cloud.subsample(30)`，从处理后的点云中选最多 30 个搜索起点。每个样本点会建立局部参考系并尝试多组夹爪姿态。

该键被读取两次：

- 写入 `CandidatesGenerator::Parameters::num_samples_`，控制点云采样。
- 写入 `HandSearch::Parameters::num_samples_`，保存到搜索参数中。

读取位置：`src/gpd/grasp_detector.cpp` 第 48～49、71～72 行。

当前 `30` 相对源码默认 `1000` 很小：

- 优点：运行快，适合快速示例。
- 缺点：目标小、点云复杂或随机采样不稳定时容易漏掉可抓区域。
- 增大后，候选覆盖率通常提高，但耗时和描述图像数量也会增加。

### 6.4 第 35 行：CPU 线程数

```cfg
num_threads = 4
```

候选生成器和手爪搜索器都读取该值。它还用于法向估计和图像生成器。

读取位置：`src/gpd/grasp_detector.cpp` 第 50～51、73～74 行。

实际并行程度还受以下条件影响：

- 编译时是否启用 OpenMP。
- CPU 核心数量。
- Eigen 和 PCL 自身线程行为。
- Eigen 分类器内部当前把 `num_threads_` 固定为 4，不直接读取本键。

线程越多不保证线性加速；小点云上线程调度成本可能抵消收益。

### 6.5 第 36 行：局部邻域半径

```cfg
nn_radius = 0.01
```

通常单位米，即 1 cm。它不是目标物体的尺寸上限，也不表示只能抓半径 1 cm 的物体。它只控制每个采样点建立局部参考系（LRF）时观察多大的表面邻域。

![nn_radius 局部邻域与夹爪候选搜索范围对比](../assets/nn_radius_local_neighborhood_gpt-image-2.png)

读取位置：`src/gpd/grasp_detector.cpp` 第 69～70 行。配置值保存为 `HandSearch::Parameters::nn_radius_frames_`。

使用链路：

```text
nn_radius = 0.01
  -> nn_radius_frames_
  -> FrameEstimator::calculateLocalFrames(...)
  -> kdtree.radiusSearch(sample, 0.01, ...)
  -> 收集该采样点 1 cm 内已有法向量
  -> LocalFrame::findAverageNormalAxis(...)
  -> 得到 normal、binormal、curvature_axis
```

算法会在整个物体表面选取多个采样点，每个采样点分别建立自己的 1 cm 局部邻域。因此物体整体可以远大于 1 cm；能否抓取主要取决于局部几何、夹爪开口、碰撞、接触和后续分类结果。

候选碰撞与接触分析使用另一个成员 `HandSearch::nn_radius_`。它不是配置中的 `nn_radius`，而是按夹爪尺寸计算：

```text
nn_radius_ = max(hand_outer_diameter - finger_width,
                 hand_depth,
                 hand_height / 2)
           = max(0.12 - 0.01, 0.06, 0.02 / 2)
           = 0.11 m
```

所以当前源码中两个半径职责不同：

| 半径 | 当前值 | 用途 |
|---|---:|---|
| `nn_radius_frames_` | `0.01 m` | 收集邻域法向量，估计采样点局部参考系 |
| `nn_radius_` | `0.11 m` | 收集夹爪附近点，检查候选碰撞、接触和对向抓取 |

影响：

- 太小：邻域点不足，局部参考系容易受点云噪声影响，候选方向不稳定。
- 太大：可能跨过物体边缘并混入其他表面或背景，局部方向被错误平均。
- 应结合点云密度、`voxel_size`、表面曲率和目标局部细节尺度调整。

注意：`nn_radius` 与 `normals_radius` 也不同。`normals_radius` 用于预处理阶段计算每个点自身的法向量；`nn_radius` 用于收集采样点附近已经算好的法向量，再建立局部参考系。

### 6.6 第 37 行：离散方向数量

```cfg
num_orientations = 8
```

每个局部参考系、每个启用手爪轴尝试 8 个离散旋转方向。`HandSearch` 在 `[-π/2, π/2)` 范围生成这些角度。

读取位置：`src/gpd/grasp_detector.cpp` 第 75～76 行。
使用位置：`src/gpd/candidate/hand_search.cpp`。

- 增大：角度搜索更细，候选数量和耗时增加。
- 减小：运行更快，但可能错过合适夹爪方向。

在当前 `hand_axes = 2` 下，每个局部邻域主要沿一个手爪轴尝试 8 个方向。

### 6.7 第 38 行：手指放置数量

```cfg
num_finger_placements = 10
```

每个方向尝试 10 个离散手指放置位置，用于寻找无碰撞且能包住目标的夹爪位置。

读取位置：`src/gpd/grasp_detector.cpp` 第 77～78 行。
使用位置：`src/gpd/candidate/hand_search.cpp`、`src/gpd/candidate/hand_set.cpp`。

增大可提高夹爪平移位置搜索密度，但增加候选评估开销。

### 6.8 第 39 行：旋转轴

```cfg
hand_axes = 2
```

`2` 不是“两根手指”或“两个夹爪”。该值被解析为整数向量 `{2}`，其中每个整数都是**旋转轴编号**。轴编号约定：

| 值 | 手爪轴 | 局部坐标轴 | 含义 |
|---:|---|---|---|
| `0` | `approach` | `X` | 夹爪接近、手指伸入方向 |
| `1` | `binormal` | `Y` | 两指开合方向 |
| `2` | `axis` | `Z` | 夹爪高度方向 |

当前配置只有一个元素 `2`，表示对每个采样点，只选择局部 `Z`/`axis` 作为旋转轴。旋转时 `axis` 保持不变，夹爪的 `approach` 和 `binormal` 围绕它改变方向。源码对应：

```cpp
const Eigen::Vector3d HandSet::AXES[3] = {
    Eigen::Vector3d::UnitX(),
    Eigen::Vector3d::UnitY(),
    Eigen::Vector3d::UnitZ()};

Eigen::Matrix3d rot =
    Eigen::AngleAxisd(angles_(i), AXES[axis]).toRotationMatrix();
```

当前 `num_orientations = 8`，角度由 `[-π/2, π/2)` 均匀取 8 个值：

```text
-90°、-67.5°、-45°、-22.5°、0°、22.5°、45°、67.5°
```

几何过滤前，每个采样点、每个旋转轴产生的方向数量为：

```text
hand_axes.size() × num_orientations
= 1 × 8
= 8 个方向
```

这与物理夹爪有几根手指无关。当前夹爪确实是二指夹爪，但“二指”来自 `FingerHand` 的几何模型；`hand_axes = 2` 中的 `2` 只是数组下标。

也可配置多个轴，例如：

```cfg
hand_axes = 0 2
```

这会解析为 `{0, 2}`，表示同时绕 `approach/X` 和 `axis/Z` 搜索。当前方向数变为 `2 × 8 = 16` 个/采样点，不是把夹爪改成两根手指。随后每个方向还会尝试 `num_finger_placements = 10` 个手指放置位置，这是另一个参数。

读取位置：`src/gpd/grasp_detector.cpp` 第 81～82 行。使用位置：`src/gpd/candidate/hand_set.cpp`。

### 6.9 第 40 行：向物体推进夹爪

```cfg
deepen_hand = 1
```

`1` 表示候选生成时尝试把夹爪沿接近方向进一步推向物体，以获得更深的抓取。

读取位置：`src/gpd/grasp_detector.cpp` 第 79～80 行。
使用位置：`src/gpd/candidate/hand_set.cpp`。

开启可能提高抓取包覆深度，但实际机械臂执行仍需要碰撞检测；GPD 局部几何可行不等于完整机械臂路径安全。

### 6.10 第 41 行：摩擦锥角

```cfg
friction_coeff = 20
```

虽然键名叫“系数”，源码把它作为**角度制**摩擦锥半角使用。`Antipodal` 中计算：

```cpp
cos(friction_coeff_ * M_PI / 180.0)
```

当前值为 20°。它决定点法向是否满足对握条件。

读取位置：`src/gpd/grasp_detector.cpp` 第 83～84 行。
使用位置：`src/gpd/candidate/antipodal.cpp`。

- 角度增大：判定更宽松，更多点可能满足摩擦锥。
- 角度减小：判定更严格，候选减少。

它不是常见物理摩擦系数 `μ`；不要直接填材料表中的无量纲摩擦系数。

### 6.11 第 42 行：对握最少点数

```cfg
min_viable = 6
```

候选两侧各至少需要 6 个满足摩擦锥条件的点，才能被标记为 antipodal/可行。

读取位置：`src/gpd/grasp_detector.cpp` 第 85～86 行。
使用位置：`src/gpd/candidate/antipodal.cpp`。

- 增大：要求更多几何证据，过滤更严格。
- 减小：稀疏点云更容易通过，但误候选可能增加。
- 该值和体素尺寸、点云密度强相关；体素变大后仍保持过高值，可能让候选全部消失。

## 7. 第 43～50 行：候选几何过滤

### 7.1 第 43 行：空行

分隔候选生成区和过滤区。

### 7.2 第 44～47 行：过滤注释

```cfg
# Filtering of candidates
#   min_aperture: the minimum gripper width
#   max_aperture: the maximum gripper width
#   workspace_grasps: dimensions of a cube centered at origin of point cloud; should be smaller than <workspace>
```

这组参数在候选生成后，由 `GraspDetector::filterGraspsWorkspace()` 使用。

同样，`workspace_grasps` 实际是六边界长方体，不要求是立方体或以原点为中心。

### 7.3 第 48 行：最小夹爪开口

```cfg
min_aperture = 0.0
```

候选抓取宽度必须大于等于 0 m。当前值不设置有效下限。

读取位置：`src/gpd/grasp_detector.cpp` 第 160 行。
过滤位置：`src/gpd/grasp_detector.cpp` 的 `filterGraspsWorkspace()`。

接真实夹爪时，应设为机械夹爪可靠闭合的最小宽度，而不是只看理论行程。

### 7.4 第 49 行：最大夹爪开口

```cfg
max_aperture = 0.085
```

候选抓取宽度必须小于等于 `0.085 m = 8.5 cm`。

读取位置：`src/gpd/grasp_detector.cpp` 第 161 行。

该值应与真实夹爪最大可用开口一致，并与 `hand_geometry.cfg` 的外宽和手指宽度保持几何一致。当前几何文件为：

```text
hand_outer_diameter = 0.12 m
finger_width = 0.01 m
```

理论内部宽度约为 `0.12 - 2 × 0.01 = 0.10 m`，而本配置进一步把可接受抓取宽度限制到 0.085 m。

### 7.5 第 50 行：抓取姿态工作空间

```cfg
workspace_grasps = -1 1 -1 1 -1 1
```

格式仍为：

```text
xmin xmax ymin ymax zmin zmax
```

过滤器不只检查抓取中心，还构造夹爪左右底部、顶部和接近点，要求这些关键点全部落在范围内。

读取位置：`src/gpd/grasp_detector.cpp` 第 158～159 行。
过滤实现：`src/gpd/grasp_detector.cpp` 的 `filterGraspsWorkspace()`。

注释建议它比 `workspace` 更小，但当前两个值完全相同。实际系统中可以：

- `workspace` 包含目标点云和少量上下文。
- `workspace_grasps` 收紧到机械臂末端安全可达区域。

## 8. 第 51～58 行：按接近方向过滤

### 8.1 第 51 行：空行

分隔两个过滤区块。

### 8.2 第 52～55 行：方向过滤注释

```cfg
# Filtering of candidates based on their approach direction
#   filter_approach_direction: turn filtering on/off
#   direction: direction to compare against
#   angle_thresh: angle in radians above which grasps are filtered
```

**命名注意：** 注释写的是 `angle_thresh`，实际配置键和源码读取键都是 `thresh_rad`。修改 `angle_thresh` 不会生效。

### 8.3 第 56 行：方向过滤开关

```cfg
filter_approach_direction = 0
```

`0` 表示关闭。因此当前运行中，第 57 行和第 58 行仍会被构造函数读取，但 `detectGrasps()` 不调用方向过滤函数。

读取位置：`src/gpd/grasp_detector.cpp` 第 169～170 行。
使用位置：`detectGrasps()` 和 `createGraspImages()`。

需要限制抓取必须从某个方向接近时改为 `1`。

### 8.4 第 57 行：目标方向

```cfg
direction = 1 0 0
```

目标方向向量是 `+X`。过滤时计算：

```text
angle = acos(direction · grasp.approach)
```

仅保留 `angle <= thresh_rad` 的候选。

源码没有归一化该向量，也没有把点积裁剪到 `[-1, 1]`，所以应提供长度为 1 的单位向量。常见例子：

```cfg
direction = 0 0 -1
```

但具体正负方向取决于点云坐标系和 `Hand::approach` 定义，不能脱离坐标系照抄。

### 8.5 第 58 行：最大方向夹角

```cfg
thresh_rad = 2.0
```

单位弧度。`2.0 rad ≈ 114.6°`。

当方向过滤开启时：

- 夹角小于等于 114.6°：保留。
- 夹角大于 114.6°：过滤。

这个阈值较宽松。若只允许接近目标方向附近 40°，可使用约 `0.698 rad`。

读取位置：`src/gpd/grasp_detector.cpp` 第 174 行。
过滤实现：`GraspDetector::filterGraspsDirection()`。

## 9. 第 59～62 行：抓取聚类

### 9.1 第 59 行：空行

区块分隔。

### 9.2 第 60～61 行：聚类注释

```cfg
# Clustering of grasps
#   min_inliers: minimum number of inliers per cluster; set to 0 to turn off clustering
```

聚类用于合并位置和姿态相近的抓取，减少重复输出。

### 9.3 第 62 行：关闭聚类

```cfg
min_inliers = 0
```

构造函数执行：

```cpp
clustering_ = std::make_unique<Clustering>(min_inliers);
cluster_grasps_ = min_inliers > 0 ? true : false;
```

当前值为 0，因此 `cluster_grasps_ = false`，`detectGrasps()` 直接把已选择抓取移动到最终列表。

读取位置：`src/gpd/grasp_detector.cpp` 第 177～179 行。
聚类实现：`src/gpd/clustering.cpp`。

设为正数后，只有内点数量达到该阈值的聚类才保留。主流程另有回退逻辑：若聚类结果不超过 3 个，会把上一步抓取补入结果。

## 10. 第 63～66 行：最终抓取选择

### 10.1 第 63 行：空行

区块分隔。

### 10.2 第 64～65 行：选择说明

```cfg
# Grasp selection
#   num_selected: number of selected grasps (sorted by score)
```

说明下一项控制保留的高分抓取数量。

### 10.3 第 66 行：选择前 5 个抓取

```cfg
num_selected = 5
```

`selectGrasps()` 使用 `std::partial_sort`，最多移动分数最高的 5 个抓取进入输出。之后如果启用聚类，还会进行聚类和最终排序。

读取位置：`src/gpd/grasp_detector.cpp` 第 185 行。
使用位置：`GraspDetector::selectGrasps()`。

实际输出可能少于 5 个：候选本来不足、过滤后不足或聚类合并都可能减少数量。

该参数只限制数量，不设置最低分数。当前 `detectGrasps()` 不使用 `min_score_` 做阈值过滤，所以即使最高的 5 个分数都很低，也可能被返回。

## 11. 第 67～82 行：可视化

### 11.1 第 67 行：空行

分隔选择和可视化区。

### 11.2 第 68～75 行：绘图开关注释

```cfg
# Visualization
#   plot_normals: plot the surface normals
#   plot_samples: plot the samples
#   plot_candidates: plot the grasp candidates
#   plot_filtered_candidates: plot the grasp candidates which remain after filtering
#   plot_valid_grasps: plot the candidates that are identified as valid grasps
#   plot_clustered_grasps: plot the grasps that after clustering
#   plot_selected_grasps: plot the selected grasps (final output)
```

这些开关调用 PCL 可视化窗口。无图形界面、SSH、容器或自动化环境中，开启后可能阻塞、无法连接显示服务器或触发图形驱动问题。

绘图实现：`include/gpd/util/plot.h`、`src/gpd/util/plot.cpp`。

### 11.3 第 76 行：法向绘图

```cfg
plot_normals = 0
```

关闭法向显示。开启后，检测前显示点云法向及相机来源。

适合排查：

- 法向是否朝向相机。
- 多相机点来源是否正确。
- 法向是否因点云噪声而紊乱。

### 11.4 第 77 行：采样点绘图

```cfg
plot_samples = 0
```

关闭样本点显示。开启后优先显示 `Cloud::getSamples()`；没有样本矩阵时显示 `getSampleIndices()`。

适合检查 `num_samples` 和采样区域是否覆盖目标。

### 11.5 第 78 行：原始候选绘图

```cfg
plot_candidates = 0
```

关闭初始抓取候选显示。开启后在工作空间、开口和方向过滤之前显示 `HandSet`。

候选数量可能很大，窗口较拥挤。

### 11.6 第 79 行：过滤后候选绘图

```cfg
plot_filtered_candidates = 0
```

关闭过滤结果显示。开启后：

1. 显示经过开口宽度和 `workspace_grasps` 过滤的候选。
2. 若方向过滤开启，再显示经过接近方向过滤的候选。

### 11.7 第 80 行：已选择抓取绘图

```cfg
plot_valid_grasps = 0
```

关闭 `selectGrasps()` 之后、聚类之前的抓取显示。

源码窗口标题是 `Valid Grasps`，但这一阶段的准确含义是“按分类分数选出的前 `num_selected` 个抓取”，不是另一个独立的真假阈值过滤阶段。

### 11.8 第 81 行：聚类结果绘图

```cfg
plot_clustered_grasps = 0
```

关闭聚类结果显示。只有 `min_inliers > 0`、聚类分支真正执行时，该开关才有机会生效。

### 11.9 第 82 行：最终结果绘图

```cfg
plot_selected_grasps = 0
```

关闭最终结果窗口。开启后，在最终分数排序和终端输出后显示抓取。

这是最适合快速观察检测结果的单个开关，但会创建交互式 PCL 窗口，程序通常需要等待窗口关闭。

## 12. 文件结尾

当前文件共有 82 个内容行。文件末尾换行不产生配置键，无额外运行时作用。

## 13. 本文件未写出但会被读取的参数

`GraspDetector` 和命令行入口还读取以下可选键。缺失时使用默认值：

| 配置键 | 默认值 | 读取者 | 当前影响 |
|---|---:|---|---|
| `model_file` | 空字符串 | `GraspDetector` | Eigen 后端不用；其他后端可能需要 |
| `device` | `0` | `GraspDetector` | `0` 对应 CPU |
| `batch_size` | `1` | `GraspDetector` | 分类器批大小 |
| `min_score` | `0` | `GraspDetector` | 被存入成员，但主检测流程未使用 |
| `remove_plane_before_image_calculation` | `0` | `GraspDetector` | 是否在生成描述图像前移除平面 |
| `normals_radius` | `0.03` | `GraspDetector` | 法向估计半径 |
| `refine_normals_k` | `0` | `GraspDetector` | 法向细化；0 为关闭 |
| `centered_at_origin` | `0` | `detect_grasps.cpp` | 开启后预处理完成再反转全部法向 |

默认值来自当前源码，不是由配置解析器全局定义；不同读取者可以为同一个键提供不同默认值。

## 14. 参数数据流速查

| 配置键 | 进入对象/字段 | 最终使用位置 |
|---|---|---|
| `hand_geometry_filename` | `HandGeometry` | 候选搜索、夹爪范围过滤、绘图 |
| `image_geometry_filename` | `ImageGeometry` | `ImageGenerator` |
| `weights_file` | `Classifier` | Eigen LeNet 推理 |
| `voxelize`、`voxel_size` | `CandidatesGenerator::Parameters` | `Cloud::voxelizeCloud` |
| `remove_outliers` | `remove_statistical_outliers_` | 当前未执行实际过滤 |
| `workspace` | `CandidatesGenerator::Parameters::workspace_` | 点云预处理裁剪 |
| `camera_position` | `view_points` | `util::Cloud`、法向朝向 |
| `sample_above_plane` | `CandidatesGenerator::Parameters` | `Cloud::sampleAbovePlane` |
| `num_samples` | 生成器和搜索参数 | 点云采样、候选覆盖率 |
| `num_threads` | 生成器和搜索参数 | 法向、搜索、图像生成 |
| `nn_radius` | `HandSearch::Parameters` | 局部邻域搜索 |
| `num_orientations` | `HandSearch::Parameters` | 离散角度搜索 |
| `num_finger_placements` | `HandSearch::Parameters` | 手指位置搜索 |
| `hand_axes` | `HandSearch::Parameters` | 旋转轴选择 |
| `deepen_hand` | `HandSearch::Parameters` | 候选推进 |
| `friction_coeff` | `Antipodal` | 摩擦锥判定 |
| `min_viable` | `Antipodal` | 两侧最少有效点数 |
| `min_aperture`、`max_aperture` | `GraspDetector` | 抓取宽度过滤 |
| `workspace_grasps` | `GraspDetector` | 完整夹爪关键点过滤 |
| `filter_approach_direction` | `GraspDetector` | 是否执行方向过滤 |
| `direction`、`thresh_rad` | `GraspDetector` | 接近方向夹角过滤 |
| `min_inliers` | `Clustering`、`cluster_grasps_` | 聚类开关和阈值 |
| `num_selected` | `num_selected_` | 高分抓取数量 |
| `plot_*` | 多个布尔成员 | PCL 调试窗口 |

## 15. 当前配置整体效果

把本文件所有有效键合起来，当前运行策略是：

```text
加载 12 cm 外宽夹爪几何
  -> 使用 60×60×15 抓取图像
  -> 加载 Eigen LeNet 15 通道权重
  -> 点云裁剪到 [-1,1]³
  -> 3 mm 体素降采样
  -> 估计法向
  -> 随机采样 30 个局部搜索点
  -> 每点沿 axis 尝试 8 个方向、每方向 10 个手指位置
  -> 按 0～8.5 cm 开口和工作空间过滤
  -> 不做接近方向过滤
  -> 分类器评分
  -> 选择最高分 5 个
  -> 不聚类
  -> 不打开可视化窗口
```

最值得按场景调整的参数通常是：

1. `workspace`、`workspace_grasps`：先把搜索限制到目标物体。
2. `camera_position`：保证法向朝向和坐标系正确。
3. `num_samples`：在速度和候选覆盖率间取舍。
4. `voxel_size`、`nn_radius`：匹配点云密度和物体尺度。
5. `min_aperture`、`max_aperture`：匹配真实夹爪行程。
6. `filter_approach_direction`、`direction`、`thresh_rad`：匹配机械臂可执行接近方向。

本文解释当前配置和源码真实行为，不修改参数值。
