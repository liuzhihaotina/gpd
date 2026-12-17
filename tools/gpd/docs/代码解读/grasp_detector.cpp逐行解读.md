# `grasp_detector.cpp` 逐行解读

- 源码：[src/gpd/grasp_detector.cpp](../../src/gpd/grasp_detector.cpp)
- 对应头文件：[include/gpd/grasp_detector.h](../../include/gpd/grasp_detector.h)
- 上层入口：[src/detect_grasps.cpp](../../src/detect_grasps.cpp)
- 相关声明解读：[grasp_detector.h 逐行解读](./grasp_detector.h逐行解读.md)
- 所属命名空间：`gpd`

> 行号按当前源码记录。源码后续增删代码后，行号可能变化；函数名和代码块是稳定定位依据。

## 1. 文件职责

`GraspDetector` 是 GPD 抓取检测流程编排器。它自己不实现局部点云搜索、抓取图像编码或神经网络推理，而是把这些模块按顺序组织起来：

```text
配置文件
  -> CandidatesGenerator
  -> HandSet / Hand 候选
  -> 工作空间、开口、接近方向过滤
  -> ImageGenerator 生成抓取描述图像
  -> Classifier 计算分数
  -> 选择、聚类、排序
  -> 返回抓取位姿
```

对应声明全部位于 `include/gpd/grasp_detector.h`。本文件实现该头文件声明的构造函数和成员函数。

## 2. 依赖和文件地图

源码只有一个直接包含：

```cpp
#include <gpd/grasp_detector.h>
```

因此本文件使用的类型主要由对应头文件传入：

| 本文件使用内容 | 声明或依赖头文件 | 作用 |
|---|---|---|
| `GraspDetector`、成员变量 | `include/gpd/grasp_detector.h` | 当前类声明 |
| `CandidatesGenerator` | `include/gpd/candidate/candidates_generator.h` | 点云预处理、候选生成 |
| `HandGeometry` | `include/gpd/candidate/hand_geometry.h` | 夹爪尺寸；见 [hand_geometry.cfg 解读](./hand_geometry.cfg逐行解读.md) |
| `HandSet`、`Hand` | `include/gpd/candidate/hand_set.h`、`hand.h` | 候选集合、单个抓取 |
| `ImageGenerator`、`ImageGeometry` | `include/gpd/descriptor/image_generator.h`、`image_geometry.h` | 抓取描述图像 |
| `Classifier` | `include/gpd/net/classifier.h` | 候选评分 |
| `Clustering` | `include/gpd/clustering.h` | 抓取聚类 |
| `Cloud` | `include/gpd/util/cloud.h` | 点云和法向数据；见 [头文件解读](./cloud.h逐行解读.md) 和 [实现解读](./cloud.cpp逐行解读.md) |
| `ConfigFile` | `include/gpd/util/config_file.h` | 配置读取；见 [头文件解读](./config_file.h逐行解读.md) 和 [实现解读](./config_file.cpp逐行解读.md) |
| `Plot` | `include/gpd/util/plot.h` | 调试可视化 |
| `Eigen` | Eigen 头文件 | 向量、矩阵、并行初始化 |
| `cv::Mat` | OpenCV 头文件 | 抓取描述图像 |
| `omp_get_wtime` | OpenMP 头文件/构建依赖 | 计时 |

`grasp_detector.cpp` 依赖 `grasp_detector.h` 的传递包含。修改公共头文件时，应保持头文件能够独立编译，不能只依赖某个 `.cpp` 恰好先包含了其他头文件。

## 3. 顶部代码：包含和命名空间

### 3.1 第 1 行：包含对应头文件

```cpp
#include <gpd/grasp_detector.h>
```

- 加载 `GraspDetector` 类声明。
- 构造函数和成员函数定义必须与头文件中的签名完全匹配。
- 使用尖括号表示按项目 include 路径搜索，构建系统通常把 `include/` 加入搜索路径。

对应头文件：`include/gpd/grasp_detector.h`。

### 3.2 第 3 行：进入 `gpd` 命名空间

```cpp
namespace gpd {
```

头文件中的 `GraspDetector` 也声明在 `gpd` 命名空间中，所以实现必须放在同一命名空间。否则 `GraspDetector::detectGrasps` 不会定义头文件声明的那个成员函数。

文件末尾第 572 行：

```cpp
}  // namespace gpd
```

关闭命名空间。注释用于帮助读者确认大括号对应关系。

## 4. 构造函数（第 5～190 行）

构造函数负责根据配置文件创建检测流程所需的对象，并把配置键转换成各模块的参数结构。

### 4.1 第 5～6 行：构造函数和 Eigen 并行初始化

```cpp
GraspDetector::GraspDetector(const std::string &config_filename) {
  Eigen::initParallel();
```

- `config_filename` 是配置文件路径。
- `const std::string &` 避免复制字符串，同时保证构造函数不修改调用方字符串。
- `Eigen::initParallel()` 初始化 Eigen 的并行支持。
- 该函数没有显式初始化列表；成员对象由默认构造，然后在函数体中赋值或创建。

对应声明：`grasp_detector.h` 第 72 行附近的构造函数。

### 4.2 第 8～10 行：读取配置

```cpp
  // Read parameters from configuration file.
  util::ConfigFile config_file(config_filename);
  config_file.ExtractKeys();
```

- 创建 `ConfigFile` 对象，保存配置文件内容。
- `ExtractKeys()` 解析键值，之后才能通过 `getValueOfKey*` 查询。
- 该对象是构造函数局部变量；参数已经被复制到各模块后，它会析构。

对应头文件：`include/gpd/util/config_file.h`。

相关逐行解读：

- [config_file.h 逐行解读](./config_file.h逐行解读.md)
- [config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)

### 4.3 第 12～19 行：读取夹爪几何

```cpp
  std::string hand_geometry_filename =
      config_file.getValueOfKeyAsString("hand_geometry_filename", "");
  if (hand_geometry_filename == "0") {
    hand_geometry_filename = config_filename;
  }
  candidate::HandGeometry hand_geom(hand_geometry_filename);
  std::cout << hand_geom;
```

逐行行为：

1. 读取 `hand_geometry_filename`。
2. 默认值为空字符串。
3. 配置值为 `0` 时，把当前主配置文件当作夹爪参数文件。
4. 通过配置文件构造 `HandGeometry`。
5. 输出夹爪尺寸，便于确认实际加载的参数。

`HandGeometry` 保存 `finger_width_`、`outer_diameter_`、`depth_`、`height_` 和 `init_bite_`。后续候选搜索和工作空间过滤都会使用这些尺寸。

对应头文件：`include/gpd/candidate/hand_geometry.h`。
对应实现：`src/gpd/candidate/hand_geometry.cpp`。
配置说明：[hand_geometry.cfg 逐行解读](./hand_geometry.cfg逐行解读.md)。

注意：如果路径为空，具体行为由 `HandGeometry` 和 `ConfigFile` 实现决定；这里没有显式的文件存在性检查。

### 4.4 第 21～44 行：读取绘图开关

```cpp
  plot_normals_ = config_file.getValueOfKey<bool>("plot_normals", false);
  plot_samples_ = config_file.getValueOfKey<bool>("plot_samples", true);
  plot_candidates_ = config_file.getValueOfKey<bool>("plot_candidates", false);
  plot_filtered_candidates_ =
      config_file.getValueOfKey<bool>("plot_filtered_candidates", false);
  plot_valid_grasps_ =
      config_file.getValueOfKey<bool>("plot_valid_grasps", false);
  plot_clustered_grasps_ =
      config_file.getValueOfKey<bool>("plot_clustered_grasps", false);
  plot_selected_grasps_ =
      config_file.getValueOfKey<bool>("plot_selected_grasps", false);
```

这些字段控制 `detectGrasps()` 和 `createGraspImages()` 中的调试窗口：

- `plot_normals_`：显示法向。
- `plot_samples_`：显示采样点或采样索引。
- `plot_candidates_`：显示初始候选。
- `plot_filtered_candidates_`：显示过滤后的候选。
- `plot_valid_grasps_`：显示分数筛选后的抓取。
- `plot_clustered_grasps_`：显示聚类结果。
- `plot_selected_grasps_`：显示最终结果。

第 39～51 行的 `printf` 只打印这些开关的当前值，不改变算法状态。默认情况下仅 `plot_samples` 为 `true`，其他绘图开关为 `false`。

对应声明：`grasp_detector.h` 的绘图成员字段，第 205～212 行附近。
对应实现：`include/gpd/util/plot.h`、`src/gpd/util/plot.cpp`。

### 4.5 第 46～65 行：创建候选生成参数

```cpp
  candidate::CandidatesGenerator::Parameters generator_params;
  generator_params.num_samples_ =
      config_file.getValueOfKey<int>("num_samples", 1000);
  generator_params.num_threads_ =
      config_file.getValueOfKey<int>("num_threads", 1);
  generator_params.remove_statistical_outliers_ =
      config_file.getValueOfKey<bool>("remove_outliers", false);
  generator_params.sample_above_plane_ =
      config_file.getValueOfKey<bool>("sample_above_plane", false);
  generator_params.voxelize_ =
      config_file.getValueOfKey<bool>("voxelize", true);
  generator_params.voxel_size_ =
      config_file.getValueOfKey<double>("voxel_size", 0.003);
  generator_params.normals_radius_ =
      config_file.getValueOfKey<double>("normals_radius", 0.03);
  generator_params.refine_normals_k_ =
      config_file.getValueOfKey<int>("refine_normals_k", 0);
  generator_params.workspace_ =
      config_file.getValueOfKeyAsStdVectorDouble("workspace", "-1 1 -1 1 -1 1");
```

`Parameters` 的声明在 `include/gpd/candidate/candidates_generator.h`。各字段含义：

| 配置键 | 参数字段 | 默认值 | 作用 |
|---|---|---:|---|
| `num_samples` | `num_samples_` | `1000` | 搜索采样点数量 |
| `num_threads` | `num_threads_` | `1` | 候选搜索线程数 |
| `remove_outliers` | `remove_statistical_outliers_` | `false` | 是否去统计离群点 |
| `sample_above_plane` | `sample_above_plane_` | `false` | 是否只采样支撑平面上方点 |
| `voxelize` | `voxelize_` | `true` | 是否体素化点云 |
| `voxel_size` | `voxel_size_` | `0.003` | 体素边长，通常单位米 |
| `normals_radius` | `normals_radius_` | `0.03` | 法向估计邻域半径 |
| `refine_normals_k` | `refine_normals_k_` | `0` | 法向细化邻居数；0 表示不细化 |
| `workspace` | `workspace_` | `-1 1 -1 1 -1 1` | 候选搜索空间 `[xmin,xmax,ymin,ymax,zmin,zmax]` |

这组参数传给 `CandidatesGenerator` 的点云预处理和候选搜索过程。声明位置：`include/gpd/candidate/candidates_generator.h` 中的 `Parameters` 结构体。实现位置：`src/gpd/candidate/candidates_generator.cpp` 和 `src/gpd/candidate/hand_search.cpp`。

### 4.6 第 67～86 行：创建手爪搜索参数

```cpp
  candidate::HandSearch::Parameters hand_search_params;
  hand_search_params.hand_geometry_ = hand_geom;
  hand_search_params.nn_radius_frames_ =
      config_file.getValueOfKey<double>("nn_radius", 0.01);
  hand_search_params.num_samples_ =
      config_file.getValueOfKey<int>("num_samples", 1000);
  hand_search_params.num_threads_ =
      config_file.getValueOfKey<int>("num_threads", 1);
  hand_search_params.num_orientations_ =
      config_file.getValueOfKey<int>("num_orientations", 8);
  hand_search_params.num_finger_placements_ =
      config_file.getValueOfKey<int>("num_finger_placements", 10);
  hand_search_params.deepen_hand_ =
      config_file.getValueOfKey<bool>("deepen_hand", true);
  hand_search_params.hand_axes_ =
      config_file.getValueOfKeyAsStdVectorInt("hand_axes", "2");
  hand_search_params.friction_coeff_ =
      config_file.getValueOfKey<double>("friction_coeff", 20.0);
  hand_search_params.min_viable_ =
      config_file.getValueOfKey<int>("min_viable", 6);
```

这组参数控制围绕局部参考系搜索夹爪姿态：

- `hand_geometry_`：真实夹爪几何。
- `nn_radius_frames_`：局部邻域半径。
- `num_samples_`：搜索起点数量。
- `num_orientations_`：离散旋转数量。
- `num_finger_placements_`：每个方向尝试的手指位置数量。
- `deepen_hand_`：是否沿接近方向推进夹爪。
- `hand_axes_`：允许旋转的手爪坐标轴。
- `friction_coeff_`：摩擦相关阈值。
- `min_viable_`：候选被判定为可行所需的最低条件。

`HandSearch::Parameters` 声明在 `include/gpd/candidate/hand_search.h`。其中 `Hand` 的位姿、`approach`、`binormal`、抓取宽度等数据由 `include/gpd/candidate/hand.h` 声明。

### 4.7 第 87～88 行：创建候选生成器

```cpp
  candidates_generator_ = std::make_unique<candidate::CandidatesGenerator>(
      generator_params, hand_search_params);
```

- 创建候选生成器。
- `std::make_unique` 把对象所有权交给成员 `candidates_generator_`。
- `CandidatesGenerator` 内部进一步创建 `HandSearch`。
- `GraspDetector` 析构时，`unique_ptr` 自动释放生成器。

对应声明：`grasp_detector.h` 第 194 行附近。
对应实现：`src/gpd/candidate/candidates_generator.cpp`。

第 112～137 行打印预处理和候选搜索参数。`printStdVector` 在本文件第 554 行和第 563 行实现，分别处理整数向量和浮点向量。

### 4.8 第 116～118 行：预留相机位置代码

```cpp
  // TODO: Set the camera position.
  //  Eigen::Matrix3Xd view_points(3,1);
  //  view_points << camera_position[0], camera_position[1], camera_position[2];
```

当前全部是注释，不会执行。它表明旧设计曾计划在此设置相机视点，但实际点云视点由 `util::Cloud` 携带。当前构造函数没有读取 `camera_position`，不能把这段注释当作已实现功能。

相关数据结构：`include/gpd/util/cloud.h`。

逐行解读：

- [cloud.h 逐行解读](./cloud.h逐行解读.md)
- [cloud.cpp 逐行解读](./cloud.cpp逐行解读.md)

### 4.9 第 120～127 行：读取抓取图像几何

```cpp
  std::string image_geometry_filename =
      config_file.getValueOfKeyAsString("image_geometry_filename", "");
  if (image_geometry_filename == "0") {
    image_geometry_filename = config_filename;
  }
  descriptor::ImageGeometry image_geom(image_geometry_filename);
  std::cout << image_geom;
```

逻辑与夹爪几何相同：

- 读取 `image_geometry_filename`。
- 值为 `0` 时复用主配置文件。
- 创建 `ImageGeometry`。
- 打印图像参数。

`ImageGeometry` 定义在 `include/gpd/descriptor/image_geometry.h`，实现位于 `src/gpd/descriptor/image_geometry.cpp`。它定义抓取图像的空间范围、分辨率等描述子参数。

### 4.10 第 129～145 行：创建分类器

```cpp
  std::string model_file = config_file.getValueOfKeyAsString("model_file", "");
  std::string weights_file =
      config_file.getValueOfKeyAsString("weights_file", "");
  if (!model_file.empty() || !weights_file.empty()) {
    int device = config_file.getValueOfKey<int>("device", 0);
    int batch_size = config_file.getValueOfKey<int>("batch_size", 1);
    classifier_ = net::Classifier::create(
        model_file, weights_file, static_cast<net::Classifier::Device>(device),
        batch_size);
    min_score_ = config_file.getValueOfKey<int>("min_score", 0);
```

- 读取模型文件和权重文件。
- 只要其中一个非空，就调用工厂方法创建分类器。
- `device` 转换为 `Classifier::Device` 枚举：CPU、GPU、VPU 或 FPGA，具体支持情况由构建选项决定。
- `batch_size` 控制推理批大小。
- 工厂返回 `shared_ptr<Classifier>`，保存到 `classifier_`。
- `min_score_` 读取配置，但本文件的 `detectGrasps()` 不使用它；阈值过滤在 `pruneGraspCandidates()` 中由调用者传入 `min_score` 完成。

对应声明：`include/gpd/net/classifier.h`。
对应工厂实现：`src/gpd/net/classifier.cpp` 或具体后端分类器实现。

第 166～173 行只打印模型路径和批大小。

**源码现状注意：** 分类器是条件创建的，但 `detectGrasps()` 第 269 行无条件调用 `classifier_->classifyImages(images)`。使用实时检测接口时必须提供有效分类器配置，否则存在空指针访问风险。

### 4.11 第 147～155 行：创建图像生成器

```cpp
  bool remove_plane = config_file.getValueOfKey<bool>(
      "remove_plane_before_image_calculation", false);

  image_generator_ = std::make_unique<descriptor::ImageGenerator>(
      image_geom, hand_search_params.num_threads_,
      hand_search_params.num_orientations_, false, remove_plane);
```

- 读取生成抓取图像前是否移除支撑平面。
- 创建 `ImageGenerator`，传入图像几何、线程数、方向数。
- 第四个构造参数固定为 `false`，表示此处不启用图像绘图。
- 最后一个参数由配置控制。

对应头文件：`include/gpd/descriptor/image_generator.h`。
对应实现：`src/gpd/descriptor/image_generator.cpp`。

### 4.12 第 157～166 行：读取候选过滤参数

```cpp
  workspace_grasps_ = config_file.getValueOfKeyAsStdVectorDouble(
      "workspace_grasps", "-1 1 -1 1 -1 1");
  min_aperture_ = config_file.getValueOfKey<double>("min_aperture", 0.0);
  max_aperture_ = config_file.getValueOfKey<double>("max_aperture", 0.085);
```

这里的 `workspace_grasps_` 与前面的 `generator_params.workspace_` 不同：

- `workspace_`：候选生成阶段的点云搜索空间。
- `workspace_grasps_`：候选生成后，针对完整夹爪姿态几何范围再次过滤。

`min_aperture_` 和 `max_aperture_` 限制抓取开口宽度。过滤实现见 `filterGraspsWorkspace()`。

第 194～201 行打印过滤参数。

### 4.13 第 168～174 行：读取接近方向过滤参数

```cpp
  filter_approach_direction_ =
      config_file.getValueOfKey<bool>("filter_approach_direction", false);
  std::vector<double> approach =
      config_file.getValueOfKeyAsStdVectorDouble("direction", "1 0 0");
  direction_ << approach[0], approach[1], approach[2];
  thresh_rad_ = config_file.getValueOfKey<double>("thresh_rad", 2.3);
```

- `filter_approach_direction_` 决定主流程是否启用方向过滤。
- `direction` 读取目标方向向量。
- Eigen 的 `<<` 把三个数写入 `direction_`。
- `thresh_rad_` 是允许的最大夹角，单位弧度。

对应声明：`grasp_detector.h` 第 220～222 行附近。
对应实现：`filterGraspsDirection()`，本文件第 423 行起。

**源码现状注意：** 代码没有在这里对 `direction_` 做归一化，也没有把点积裁剪到 `[-1, 1]`；配置方向应为单位向量，实际工程中还应注意浮点误差对 `acos()` 的影响。

### 4.14 第 176～182 行：创建聚类器

```cpp
  int min_inliers = config_file.getValueOfKey<int>("min_inliers", 1);
  clustering_ = std::make_unique<Clustering>(min_inliers);
  cluster_grasps_ = min_inliers > 0 ? true : false;
```

- `min_inliers` 是聚类要求的最小内点数。
- 创建 `Clustering` 并转移给 `clustering_`。
- `min_inliers > 0` 时启用聚类；否则跳过聚类。

对应声明：`include/gpd/clustering.h`。
对应实现：`src/gpd/clustering.cpp`。

### 4.15 第 184～185 行：读取选择数量

```cpp
  num_selected_ = config_file.getValueOfKey<int>("num_selected", 100);
```

最终在 `selectGrasps()` 中最多保留 `num_selected_` 个高分抓取。它不是分数阈值。

### 4.16 第 187～190 行：创建绘图器

```cpp
  plotter_ = std::make_unique<util::Plot>(hand_search_params.hand_axes_.size(),
                                          hand_search_params.num_orientations_);
```

绘图器需要知道：

- 搜索使用的手爪旋转轴数量。
- 每个局部区域尝试的方向数量。

对象所有权由 `plotter_` 管理。对应声明和实现分别是 `include/gpd/util/plot.h`、`src/gpd/util/plot.cpp`。

## 5. `detectGrasps()`：完整检测流程（第 192～328 行）

### 5.1 第 192～201 行：初始化和空点云检查

```cpp
std::vector<std::unique_ptr<candidate::Hand>> GraspDetector::detectGrasps(
    const util::Cloud &cloud) {
  double t0_total = omp_get_wtime();
  std::vector<std::unique_ptr<candidate::Hand>> hands_out;
```

- 输入是只读的 `Cloud` 引用。
- 返回值是 `Hand` 对象的独占所有权集合。
- `t0_total` 记录总耗时起点。
- `hands_out` 是空结果，所有失败分支都返回它。

```cpp
  const candidate::HandGeometry &hand_geom =
      candidates_generator_->getHandSearchParams().hand_geometry_;
```

从候选生成器取出夹爪几何，只读引用，不复制对象。该几何用于后续绘图。

```cpp
  if (cloud.getCloudOriginal()->size() == 0) {
    printf("ERROR: Point cloud is empty!");
    hands_out.resize(0);
    return hands_out;
  }
```

原始点云为空时立刻返回。`resize(0)` 对刚创建的空向量没有实际必要，但明确表达空结果。

对应接口：`include/gpd/util/cloud.h` 的 `getCloudOriginal()`；函数声明：`grasp_detector.h` 的 `detectGrasps()`。

### 5.2 第 207～220 行：可视化样本和法向

```cpp
  if (plot_samples_) {
    if (cloud.getSamples().cols() > 0) {
      plotter_->plotSamples(cloud.getSamples(), cloud.getCloudProcessed());
    } else if (cloud.getSampleIndices().size() > 0) {
      plotter_->plotSamples(cloud.getSampleIndices(),
                            cloud.getCloudProcessed());
    }
  }
```

- 只有开启 `plot_samples_` 才绘图。
- 优先使用已经存储的样本矩阵。
- 没有样本矩阵时，使用样本索引。
- 没有任何样本时不执行绘图。
- 使用处理后的点云作为绘图背景。

```cpp
  if (plot_normals_) {
    std::cout << "Plotting normals for different camera sources\n";
    plotter_->plotNormals(cloud);
  }
```

开启 `plot_normals_` 后显示点云法向及不同相机来源信息。对应实现位于 `src/gpd/util/plot.cpp`。

### 5.3 第 222～234 行：生成候选

```cpp
  double t0_candidates = omp_get_wtime();
  std::vector<std::unique_ptr<candidate::HandSet>> hand_set_list =
      candidates_generator_->generateGraspCandidateSets(cloud);
  printf("Generated %zu hand sets.\n", hand_set_list.size());
  if (hand_set_list.size() == 0) {
    return hands_out;
  }
```

- 记录候选生成耗时。
- `CandidatesGenerator` 返回多个 `HandSet`。
- 一个 `HandSet` 共享一个局部邻域和局部参考系，内部包含多个不同方向或手指位置的 `Hand`。
- 没有候选时结束检测。

```cpp
  double t_candidates = omp_get_wtime() - t0_candidates;
```

计算候选生成耗时，后面打印。

```cpp
  if (plot_candidates_) {
    plotter_->plotFingers3D(hand_set_list, cloud.getCloudOriginal(),
                            "Grasp candidates", hand_geom);
  }
```

可选显示初始候选。候选生成器声明：`include/gpd/candidate/candidates_generator.h`；实现：`src/gpd/candidate/candidates_generator.cpp`。

### 5.4 第 236～258 行：几何过滤

```cpp
  double t0_filter = omp_get_wtime();
  std::vector<std::unique_ptr<candidate::HandSet>> hand_set_list_filtered =
      filterGraspsWorkspace(hand_set_list, workspace_grasps_);
```

过滤函数接收非常量引用，因此会移动其中保留下来的 `HandSet`。返回值是过滤后的集合。

```cpp
  if (hand_set_list_filtered.size() == 0) {
    return hands_out;
  }
```

没有通过工作空间或夹爪开口检查的候选时提前返回。

```cpp
  if (plot_filtered_candidates_) {
    plotter_->plotFingers3D(hand_set_list_filtered, cloud.getCloudOriginal(),
                            "Filtered Grasps (Aperture, Workspace)", hand_geom);
  }
```

可视化第一次过滤结果。

```cpp
  if (filter_approach_direction_) {
    hand_set_list_filtered =
        filterGraspsDirection(hand_set_list_filtered, direction_, thresh_rad_);
```

如果配置启用，再按夹爪接近方向过滤。该函数同样会移动保留下来的 `HandSet`。

```cpp
    if (plot_filtered_candidates_) {
      plotter_->plotFingers3D(hand_set_list_filtered, cloud.getCloudOriginal(),
                              "Filtered Grasps (Approach)", hand_geom);
    }
  }
```

可视化方向过滤结果。

```cpp
  double t_filter = omp_get_wtime() - t0_filter;
  if (hand_set_list_filtered.size() == 0) {
    return hands_out;
  }
```

计算过滤耗时。如果方向过滤后没有候选，返回空结果。

`t_filter` 当前只计算，没有输出；后面的运行时间打印把过滤和聚类打印代码注释掉了。

### 5.5 第 260～265 行：生成抓取描述子

```cpp
  double t0_images = omp_get_wtime();
  std::vector<std::unique_ptr<candidate::Hand>> hands;
  std::vector<std::unique_ptr<cv::Mat>> images;
  image_generator_->createImages(cloud, hand_set_list_filtered, images, hands);
  double t_images = omp_get_wtime() - t0_images;
```

- 创建输出容器 `images` 和 `hands`。
- `ImageGenerator` 为每个有效候选生成一张 `cv::Mat` 抓取图像，并输出对应 `Hand`。
- `images[i]` 与 `hands[i]` 必须一一对应。
- `Hand` 从 `HandSet` 中提取后进入新的独占指针容器。

对应接口：`include/gpd/descriptor/image_generator.h` 的 `createImages()`；实现：`src/gpd/descriptor/image_generator.cpp`。

### 5.6 第 267～273 行：分类器评分

```cpp
  double t0_classify = omp_get_wtime();
  std::vector<float> scores = classifier_->classifyImages(images);
  for (int i = 0; i < hands.size(); i++) {
    hands[i]->setScore(scores[i]);
  }
  double t_classify = omp_get_wtime() - t0_classify;
```

- 把所有抓取描述图像送入分类器。
- 返回一个浮点分数数组。
- 把第 `i` 个分数写回第 `i` 个 `Hand`。
- 计算分类耗时。

这里存在两个隐含前提：

1. `classifier_` 已成功创建。
2. `scores.size()` 等于 `hands.size()`。

当前代码没有检查这两个条件。分类器抽象接口声明在 `include/gpd/net/classifier.h`；`Hand::setScore()` 声明在 `include/gpd/candidate/hand.h`。

### 5.7 第 275～280 行：选择高分抓取

```cpp
  hands = selectGrasps(hands);
  if (plot_valid_grasps_) {
    plotter_->plotFingers3D(hands, cloud.getCloudOriginal(), "Valid Grasps",
                            hand_geom);
  }
```

`selectGrasps()` 最多保留 `num_selected_` 个分数最高的抓取。它会移动 `unique_ptr`，因此原 `hands` 中被移出的元素不再拥有对象。

这里的绘图标签叫 `Valid Grasps`，实际含义是“经过分数排序并截取后的抓取”，不代表这里执行了独立的布尔可行性验证。

### 5.8 第 282～302 行：聚类

```cpp
  double t0_cluster = omp_get_wtime();
  std::vector<std::unique_ptr<candidate::Hand>> clusters;
  if (cluster_grasps_) {
    clusters = clustering_->findClusters(hands);
    printf("Found %d clusters.\n", (int)clusters.size());
```

- 开始记录聚类耗时。
- `clusters` 保存聚类后的代表抓取。
- 启用聚类时，把已选择的抓取传给 `Clustering`。
- 聚类器通常用于合并空间和姿态相近的抓取，减少重复结果。

```cpp
    if (clusters.size() <= 3) {
      printf(
          "Not enough clusters found! Adding all grasps from previous step.");
      for (int i = 0; i < hands.size(); i++) {
        clusters.push_back(std::move(hands[i]));
      }
    }
```

聚类数量不超过 3 时，代码把上一步剩余的抓取追加到 `clusters`。这是一种回退策略，避免聚类结果过少。循环通过 `std::move` 转移所有权；移动后 `hands[i]` 为空。

```cpp
    if (plot_clustered_grasps_) {
      plotter_->plotFingers3D(clusters, cloud.getCloudOriginal(),
                              "Clustered Grasps", hand_geom);
    }
  } else {
    clusters = std::move(hands);
  }
  double t_cluster = omp_get_wtime() - t0_cluster;
```

未启用聚类时，直接把 `hands` 整体移动到 `clusters`。`t_cluster` 当前只计算，后续输出被注释。

对应头文件：`include/gpd/clustering.h`、`include/gpd/candidate/hand.h`。
对应实现：`src/gpd/clustering.cpp`。

### 5.9 第 304～328 行：排序、计时和返回

```cpp
  std::sort(clusters.begin(), clusters.end(), isScoreGreater);
  printf("======== Selected grasps ========\n");
  for (int i = 0; i < clusters.size(); i++) {
    std::cout << "Grasp " << i << ": " << clusters[i]->getScore() << "\n";
  }
  printf("Selected the %d best grasps.\n", (int)clusters.size());
```

- 使用 `isScoreGreater` 按分数降序排序。
- 输出每个最终抓取的分数。
- 输出数量。这里的数量可能小于 `num_selected_`，因为前面可能没有足够候选或聚类合并了候选。

```cpp
  double t_total = omp_get_wtime() - t0_total;

  printf("======== RUNTIMES ========\n");
  printf(" 1. Candidate generation: %3.4fs\n", t_candidates);
  printf(" 2. Descriptor extraction: %3.4fs\n", t_images);
  printf(" 3. Classification: %3.4fs\n", t_classify);
  // printf(" Filtering: %3.4fs\n", t_filter);
  // printf(" Clustering: %3.4fs\n", t_cluster);
  printf("==========\n");
  printf(" TOTAL: %3.4fs\n", t_total);
```

记录并打印候选生成、描述子生成、分类和总耗时。过滤、聚类计时变量仍然计算，但对应打印代码被注释。

```cpp
  if (plot_selected_grasps_) {
    plotter_->plotFingers3D(clusters, cloud.getCloudOriginal(),
                            "Selected Grasps", hand_geom, false);
  }

  return clusters;
}
```

最后按配置显示结果，并返回 `clusters`。调用方取得返回容器后拥有这些 `Hand` 对象的所有权。

## 6. 点云预处理（第 330～332 行）

```cpp
void GraspDetector::preprocessPointCloud(util::Cloud &cloud) {
  candidates_generator_->preprocessPointCloud(cloud);
}
```

这是一个薄封装：`GraspDetector` 把可变 `Cloud` 转交给 `CandidatesGenerator`。可能执行体素化、去离群点、工作空间裁剪、法向估计和采样等操作，具体行为由候选生成器参数决定。

- 输入是非常量引用，调用方看到的 `Cloud` 可能被更新。
- 没有返回值，结果写回 `cloud` 内部。
- 声明：`include/gpd/grasp_detector.h` 的 `preprocessPointCloud()`。
- 下游声明/实现：`include/gpd/candidate/candidates_generator.h`、`src/gpd/candidate/candidates_generator.cpp`。

## 7. 工作空间和夹爪开口过滤（第 334～398 行）

### 7.1 第 334～343 行：函数入口和几何参数

```cpp
std::vector<std::unique_ptr<candidate::HandSet>>
GraspDetector::filterGraspsWorkspace(
    std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    const std::vector<double> &workspace) const {
  int remaining = 0;
  std::vector<std::unique_ptr<candidate::HandSet>> hand_set_list_out;
  printf("Filtering grasps outside of workspace ...\n");

  const candidate::HandGeometry &hand_geometry =
      candidates_generator_->getHandSearchParams().hand_geometry_;
```

- 输入是可移动的 `HandSet` 指针容器。
- `workspace` 是六个边界值：`xmin xmax ymin ymax zmin zmax`。
- `const` 成员函数表示不修改 `GraspDetector` 的成员状态。
- `remaining` 统计通过过滤的单个 `Hand` 数量。
- 取出夹爪几何，用于估计完整夹爪是否落在工作空间内。

对应声明：`grasp_detector.h` 的 `filterGraspsWorkspace()`。

### 7.2 第 345～365 行：遍历候选并计算夹爪包围点

```cpp
  for (int i = 0; i < hand_set_list.size(); i++) {
    const std::vector<std::unique_ptr<candidate::Hand>> &hands =
        hand_set_list[i]->getHands();
    Eigen::Array<bool, 1, Eigen::Dynamic> is_valid =
        hand_set_list[i]->getIsValid();

    for (int j = 0; j < hands.size(); j++) {
      if (!is_valid(j)) {
        continue;
      }
```

- 外层遍历局部邻域对应的 `HandSet`。
- `getHands()` 返回内部抓取列表的只读引用。
- `getIsValid()` 返回有效性数组，但这里按值复制；修改只作用于本次过滤，再通过 `setIsValid()` 写回。
- 已经无效的抓取跳过，避免重复计算。

```cpp
      double half_width = 0.5 * hand_geometry.outer_diameter_;
      Eigen::Vector3d left_bottom =
          hands[j]->getPosition() + half_width * hands[j]->getBinormal();
      Eigen::Vector3d right_bottom =
          hands[j]->getPosition() - half_width * hands[j]->getBinormal();
      Eigen::Vector3d left_top =
          left_bottom + hand_geometry.depth_ * hands[j]->getApproach();
      Eigen::Vector3d right_top =
          left_bottom + hand_geometry.depth_ * hands[j]->getApproach();
      Eigen::Vector3d approach =
          hands[j]->getPosition() - 0.05 * hands[j]->getApproach();
```

这些点近似描述夹爪外形：

- `left_bottom`、`right_bottom`：夹爪底部两侧。
- `left_top`、`right_top`：沿接近方向推进 `depth_` 后的两侧。
- `approach`：从抓取位置沿接近方向反向偏移 5 cm 的接近点。

**源码现状注意：** `right_top` 当前也从 `left_bottom` 计算，而不是从 `right_bottom` 计算。这可能使工作空间包围范围低估右侧顶部位置；这里只记录源码行为，不改动算法。

### 7.3 第 366～397 行：按 XYZ 和开口宽度过滤

```cpp
      Eigen::VectorXd x(5), y(5), z(5);
      x << left_bottom(0), right_bottom(0), left_top(0), right_top(0),
          approach(0);
      y << left_bottom(1), right_bottom(1), left_top(1), right_top(1),
          approach(1);
      z << left_bottom(2), right_bottom(2), left_top(2), right_top(2),
          approach(2);
```

把五个关键点的坐标分别放入三个 Eigen 向量，后面用 `minCoeff()` 和 `maxCoeff()` 得到包围范围。

```cpp
      if (hands[j]->getGraspWidth() >= min_aperture_ &&
          hands[j]->getGraspWidth() <= max_aperture_ &&
          x.minCoeff() >= workspace[0] && x.maxCoeff() <= workspace[1] &&
          y.minCoeff() >= workspace[2] && y.maxCoeff() <= workspace[3] &&
          z.minCoeff() >= workspace[4] && z.maxCoeff() <= workspace[5]) {
        is_valid(j) = true;
        remaining++;
      } else {
        is_valid(j) = false;
      }
```

候选必须同时满足：

1. 抓取宽度在 `[min_aperture_, max_aperture_]` 内。
2. 五个关键点的 X 范围在 `workspace[0:2]` 内。
3. Y 范围在 `workspace[2:4]` 内。
4. Z 范围在 `workspace[4:6]` 内。

失败任意一项就把对应 `is_valid(j)` 设为 `false`。

```cpp
    }

    if (is_valid.any()) {
      hand_set_list_out.push_back(std::move(hand_set_list[i]));
      hand_set_list_out[hand_set_list_out.size() - 1]->setIsValid(is_valid);
    }
  }
```

只有至少包含一个有效抓取的 `HandSet` 才被保留。`std::move` 把 `unique_ptr<HandSet>` 从输入容器转移到输出容器；输入容器同一位置变为空指针。

```cpp
  printf("Number of grasp candidates within workspace and gripper width: %d\n",
         remaining);

  return hand_set_list_out;
}
```

打印通过的单个抓取数量，返回过滤后的集合。

## 8. 候选生成接口（第 400～403 行）

```cpp
std::vector<std::unique_ptr<candidate::HandSet>>
GraspDetector::generateGraspCandidates(const util::Cloud &cloud) {
  return candidates_generator_->generateGraspCandidateSets(cloud);
}
```

公开接口名称是 `generateGraspCandidates`，实际调用的是候选生成器的 `generateGraspCandidateSets`，因此返回的是 `HandSet` 集合，而不是扁平的 `Hand` 列表。这里不做过滤、分类或排序。

声明：`include/gpd/grasp_detector.h`。
实现：`include/gpd/candidate/candidates_generator.h`、`src/gpd/candidate/candidates_generator.cpp`。

## 9. 选择高分抓取（第 405～421 行）

```cpp
std::vector<std::unique_ptr<candidate::Hand>> GraspDetector::selectGrasps(
    std::vector<std::unique_ptr<candidate::Hand>> &hands) const {
  printf("Selecting the %d highest scoring grasps ...\n", num_selected_);

  int middle = std::min((int)hands.size(), num_selected_);
  std::partial_sort(hands.begin(), hands.begin() + middle, hands.end(),
                    isScoreGreater);
```

- `middle` 是实际选择数量，防止请求数量超过候选数量。
- `partial_sort` 只保证前 `middle` 个元素按分数降序排列，不要求后面的元素有序。
- 比较器 `isScoreGreater` 在头文件中定义为静态内联函数。

```cpp
  std::vector<std::unique_ptr<candidate::Hand>> hands_out;

  for (int i = 0; i < middle; i++) {
    hands_out.push_back(std::move(hands[i]));
    printf(" grasp #%d, score: %3.4f\n", i, hands_out[i]->getScore());
  }

  return hands_out;
}
```

只移动前 `middle` 个抓取到输出容器，调用方获得对象所有权。若 `num_selected_` 为负数，当前代码没有显式防护，`hands.begin() + middle` 可能产生非法迭代器；配置应使用非负值。

## 10. 接近方向过滤（第 422～456 行）

```cpp
std::vector<std::unique_ptr<candidate::HandSet>>
GraspDetector::filterGraspsDirection(
    std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    const Eigen::Vector3d &direction, const double thresh_rad) {
```

函数接收候选集合、目标接近方向和最大允许夹角。没有 `const` 成员限定，因为函数会通过移动指针构造输出集合，虽然没有直接修改配置成员。

```cpp
  std::vector<std::unique_ptr<candidate::HandSet>> hand_set_list_out;
  int remaining = 0;

  for (int i = 0; i < hand_set_list.size(); i++) {
    const std::vector<std::unique_ptr<candidate::Hand>> &hands =
        hand_set_list[i]->getHands();
    Eigen::Array<bool, 1, Eigen::Dynamic> is_valid =
        hand_set_list[i]->getIsValid();
```

和工作空间过滤一样，复制有效性数组，在本轮过滤后写回保留下来的 `HandSet`。

```cpp
    for (int j = 0; j < hands.size(); j++) {
      if (is_valid(j)) {
        double angle = acos(direction.transpose() * hands[j]->getApproach());
        if (angle > thresh_rad) {
          is_valid(j) = false;
        } else {
          remaining++;
        }
      }
    }
```

对当前有效抓取计算目标方向与抓取 `approach` 向量的夹角：

```text
angle = acos(direction · hand.approach)
```

超过阈值的候选标记为无效，否则计数保留。

```cpp
    if (is_valid.any()) {
      hand_set_list_out.push_back(std::move(hand_set_list[i]));
      hand_set_list_out[hand_set_list_out.size() - 1]->setIsValid(is_valid);
    }
  }

  printf("Number of grasp candidates with correct approach direction: %d\n",
         remaining);

  return hand_set_list_out;
}
```

只保留仍有有效抓取的集合，并转移其所有权。

**源码现状注意：** `acos()` 要求点积在 `[-1, 1]`，且这里没有显式归一化 `direction` 与 `getApproach()` 返回向量，也没有数值裁剪。配置方向应为单位向量，抓取方向也应满足单位向量约定。

声明：`include/gpd/grasp_detector.h`。
相关类型：`include/gpd/candidate/hand.h`。

## 11. 只创建抓取图像（第 458～521 行）

### 11.1 空点云和可视化

```cpp
bool GraspDetector::createGraspImages(
    util::Cloud &cloud,
    std::vector<std::unique_ptr<candidate::Hand>> &hands_out,
    std::vector<std::unique_ptr<cv::Mat>> &images_out) {
  if (cloud.getCloudOriginal()->size() == 0) {
    printf("ERROR: Point cloud is empty!");
    hands_out.resize(0);
    images_out.resize(0);
    return false;
  }
```

该公开接口与 `detectGrasps()` 不同：它要求可变 `Cloud`，并通过两个输出引用返回候选抓取和描述图像；返回 `false` 表示没有候选。

后面的样本、法向绘图代码与 `detectGrasps()` 相同：根据 `plot_samples_`、`plot_normals_` 控制调试显示。

### 11.2 生成和过滤候选

```cpp
  std::vector<std::unique_ptr<candidate::HandSet>> hand_set_list =
      candidates_generator_->generateGraspCandidateSets(cloud);
  printf("Generated %zu hand sets.\n", hand_set_list.size());
  if (hand_set_list.size() == 0) {
    hands_out.resize(0);
    images_out.resize(0);
    return false;
  }
```

生成候选集合。为空时清空两个输出并返回 `false`。

接着使用与主流程相同的 `filterGraspsWorkspace()`，可选调用 `filterGraspsDirection()`，并根据 `plot_filtered_candidates_` 绘图。

```cpp
  image_generator_->createImages(cloud, hand_set_list_filtered, images_out,
                                 hands_out);

  return true;
}
```

最终只创建描述图像和对应 `Hand`，不调用分类器、不排序、不聚类。调用者应使用 `hands_out[i]` 与 `images_out[i]` 的索引对应关系。

对应接口和实现：`include/gpd/descriptor/image_generator.h`、`src/gpd/descriptor/image_generator.cpp`。

**源码现状注意：** 过滤后即使 `hand_set_list_filtered` 为空，函数仍继续调用 `createImages()`，最后无条件返回 `true`。调用者不能只根据返回值判断是否得到有效抓取，还应检查两个输出容器。

## 12. 评估 ground truth（第 523～527 行）

```cpp
std::vector<int> GraspDetector::evalGroundTruth(
    const util::Cloud &cloud_gt,
    std::vector<std::unique_ptr<candidate::Hand>> &hands) {
  return candidates_generator_->reevaluateHypotheses(cloud_gt, hands);
}
```

把已有抓取放到 `cloud_gt` 上重新评估，返回每个抓取的整数标签。典型用途是训练数据或评估流程，不是 `detectGrasps()` 的实时主链路。

- `cloud_gt` 只读，常见输入是网格或高质量 ground-truth 点云。
- `hands` 是可变引用，下游可以读取或更新候选。
- 具体算法由 `CandidatesGenerator::reevaluateHypotheses()` 实现。

对应头文件：`include/gpd/grasp_detector.h`、`include/gpd/candidate/candidates_generator.h`。

## 13. 按分数阈值裁剪候选（第 529～552 行）

```cpp
std::vector<std::unique_ptr<candidate::Hand>>
GraspDetector::pruneGraspCandidates(
    const util::Cloud &cloud,
    const std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    double min_score) {
```

输入点云、候选集合和最低分数，输出达到阈值的单个抓取。候选集合是只读引用；图像生成器只读取它们。

```cpp
  std::vector<std::unique_ptr<candidate::Hand>> hands;
  std::vector<std::unique_ptr<cv::Mat>> images;
  image_generator_->createImages(cloud, hand_set_list, images, hands);

  std::vector<float> scores = classifier_->classifyImages(images);
  std::vector<std::unique_ptr<candidate::Hand>> hands_out;
```

先生成图像，再分类。分类器返回分数，要求与 `hands` 数量一致。

```cpp
  for (int i = 0; i < hands.size(); i++) {
    if (scores[i] > min_score) {
      hands[i]->setScore(scores[i]);
      hands_out.push_back(std::move(hands[i]));
    }
  }

  return hands_out;
}
```

只保留严格大于 `min_score` 的抓取，并把分数写回对象。与 `detectGrasps()` 不同，这里是分数阈值过滤，不是保留固定数量的 `partial_sort`。

**源码现状注意：** 函数无条件使用 `classifier_`，同样要求构造函数已创建分类器；未检查分数数量和候选数量是否一致。

## 14. 向量打印重载（第 554～570 行）

### 14.1 整数向量

```cpp
void GraspDetector::printStdVector(const std::vector<int> &v,
                                   const std::string &name) const {
  printf("%s: ", name.c_str());
  for (int i = 0; i < v.size(); i++) {
    printf("%d ", v[i]);
  }
  printf("\n");
}
```

按整数格式打印配置向量。`const` 引用避免复制，成员函数的 `const` 表示不修改检测器。

### 14.2 浮点向量

```cpp
void GraspDetector::printStdVector(const std::vector<double> &v,
                                   const std::string &name) const {
  printf("%s: ", name.c_str());
  for (int i = 0; i < v.size(); i++) {
    printf("%3.2f ", v[i]);
  }
  printf("\n");
}
```

与整数版本通过参数类型重载；浮点数固定打印两位小数。两个函数都是私有辅助函数，声明在 `grasp_detector.h` 的 `private` 区域。

## 15. 运行时数据和所有权

| 阶段 | 主要数据 | 所有权行为 |
|---|---|---|
| 点云输入 | `const util::Cloud &` | 检测主流程只读 |
| 候选生成 | `vector<unique_ptr<HandSet>>` | 生成器返回所有权 |
| 过滤 | `HandSet` 容器 | 通过 `std::move` 转移保留集合 |
| 描述子生成 | `vector<unique_ptr<cv::Mat>>`、`vector<unique_ptr<Hand>>` | 图像与抓取按索引对应 |
| 分类 | `vector<float>` | 分数写入 `Hand` |
| 选择 | `vector<unique_ptr<Hand>>` | 只移动前 `num_selected_` 个 |
| 聚类 | `vector<unique_ptr<Hand>>` | 代表抓取或回退抓取进入输出 |
| 返回 | `clusters` | 调用方接管返回对象 |

## 16. 源码现状检查清单

以下是阅读当前实现时需要记住的事实：

- 分类器按模型路径条件创建，但检测和裁剪接口无条件调用分类器。
- `right_top` 使用 `left_bottom` 计算，可能是几何实现疑点。
- 方向过滤的 `acos()` 前没有归一化和数值裁剪。
- `min_score_` 读取后没有参与 `detectGrasps()` 主流程。
- `createGraspImages()` 过滤后无候选时仍返回 `true`。
- `scores[i]` 默认与 `hands[i]` 一一对应，代码没有边界检查。
- `std::move` 之后，原 `unique_ptr` 位置不再拥有对象。
- `num_selected_`、工作空间向量长度等配置值没有在本类中显式校验。
- 本文只解释源码，不对上述行为做修复。
