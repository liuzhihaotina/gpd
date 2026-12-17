# `grasp_detector.h` 逐行解读

- 头文件：[include/gpd/grasp_detector.h](../../include/gpd/grasp_detector.h)
- 对应实现：[src/gpd/grasp_detector.cpp](../../src/gpd/grasp_detector.cpp)
- 实现解读：[grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)
- 上层入口：[src/detect_grasps.cpp](../../src/detect_grasps.cpp)

> 行号按当前头文件记录。源码调整后，行号可能变化；类成员和函数名是稳定定位依据。

## 1. 文件职责

`grasp_detector.h` 声明 `gpd::GraspDetector`：

- 对外提供点云预处理、候选生成、抓取检测、描述子生成和候选评估接口。
- 保存候选生成器、图像生成器、分类器、聚类器和绘图器。
- 保存从配置文件读取的过滤、选择和绘图参数。

具体函数体位于 `src/gpd/grasp_detector.cpp`。头文件是调用方编译时看到的公共契约；实现文件负责运行逻辑。

## 2. 版权和头文件保护（第 1～34 行）

第 1～32 行是 BSD License。它规定代码使用、修改和再发布条件。复用或分发项目代码时，需要保留版权声明、许可条件和免责声明。

```cpp
#ifndef GRASP_DETECTOR_H_
#define GRASP_DETECTOR_H_
```

这是传统头文件保护：

1. 第一次包含时，宏 `GRASP_DETECTOR_H_` 未定义，继续处理文件。
2. 随后定义宏。
3. 再次包含时，条件不成立，跳过文件内容。

文件末尾：

```cpp
#endif /* GRASP_DETECTOR_H_ */
```

关闭保护。它防止同一编译单元重复定义类。

## 3. 依赖头文件（第 36～54 行）

### 3.1 C++ 标准库

```cpp
#include <algorithm>
#include <memory>
#include <vector>
```

- `<algorithm>`：为类内联比较器以及相关算法提供标准算法声明；实际排序调用位于 `.cpp`。
- `<memory>`：提供 `std::unique_ptr` 和 `std::shared_ptr`。
- `<vector>`：提供参数数组、候选容器和返回值容器。

头文件中的接口直接暴露了这些 STL 类型，因此必须在头文件中包含，而不能只在 `.cpp` 中包含。

### 3.2 PCL

```cpp
#include <pcl/common/common.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
```

这些是点云类型、PCD 读写和滤波相关依赖。当前 `GraspDetector` 的直接公开接口使用 `util::Cloud`，而 `util::Cloud` 和项目其他组件依赖 PCL。部分 PCL include 可能是历史遗留或传递依赖，但它们目前属于该公共头文件的编译依赖集合。

### 3.3 GPD 模块

```cpp
#include <gpd/candidate/candidates_generator.h>
#include <gpd/candidate/hand_geometry.h>
#include <gpd/candidate/hand_set.h>
#include <gpd/clustering.h>
#include <gpd/descriptor/image_generator.h>
#include <gpd/net/classifier.h>
#include <gpd/util/config_file.h>
#include <gpd/util/plot.h>
```

| Include | 主要类型 | 在 `GraspDetector` 中的用途 |
|---|---|---|
| `candidates_generator.h` | `CandidatesGenerator` | 预处理点云、生成候选 |
| `hand_geometry.h` | `HandGeometry` | 读取和保存夹爪尺寸；见 [hand_geometry.cfg 解读](./hand_geometry.cfg逐行解读.md) |
| `hand_set.h` | `HandSet`、`Hand` 相关定义 | 保存局部候选集合 |
| `clustering.h` | `Clustering` | 合并相近抓取 |
| `image_generator.h` | `ImageGenerator`、`ImageGeometry` | 生成抓取描述图像 |
| `classifier.h` | `Classifier` | 对描述图像评分 |
| `config_file.h` | `ConfigFile` | 构造函数读取配置；见 [头文件解读](./config_file.h逐行解读.md) 和 [实现解读](./config_file.cpp逐行解读.md) |
| `plot.h` | `Plot` | 调试可视化 |

由于 `GraspDetector` 的函数签名直接使用 `HandSet`、`Hand`、`Cloud` 和 `cv::Mat`，这些类型需要在声明时可见。

`Cloud` 关联文档：

- [cloud.h 逐行解读](./cloud.h逐行解读.md)
- [cloud.cpp 逐行解读](./cloud.cpp逐行解读.md)

`ConfigFile` 关联文档：

- [config_file.h 逐行解读](./config_file.h逐行解读.md)
- [config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)

## 4. 命名空间（第 56～57 行）

```cpp
namespace gpd {
```

项目所有核心类型放入 `gpd` 命名空间，避免与其他库或应用代码中的同名类型冲突。文件末尾第 228 行关闭它；第 230 行关闭头文件保护：

```cpp
}  // namespace gpd
```

调用方通常写：

```cpp
gpd::GraspDetector detector(config_filename);
```

也可以通过 `using` 声明省略命名空间，但大型工程中应谨慎使用。

## 5. 类注释和类声明（第 59～70 行）

```cpp
/**
 * \brief Detect grasp poses in point clouds.
 *
 * This class detects grasp poses in a point clouds by first creating a large
 * set of grasp candidates, and then classifying each of them as a grasp or not.
 */
class GraspDetector {
```

Doxygen 注释概括算法职责：先生成大量候选，再对候选分类。`class` 默认成员访问权限是 `private`，所以代码显式写出 `public:`，把需要给调用方使用的接口公开。

实现文件中的完整流程：

```text
Cloud
  -> CandidatesGenerator
  -> HandSet
  -> 几何过滤
  -> ImageGenerator
  -> Classifier
  -> 选择 / 聚类 / 排序
  -> Hand 列表
```

## 6. public 接口（第 68～186 行）

### 6.1 第 68～72 行：构造函数

```cpp
GraspDetector(const std::string &config_filename);
```

- 接收配置文件路径。
- 没有默认构造函数，调用方必须提供配置文件。
- 构造函数体在 `src/gpd/grasp_detector.cpp` 第 5 行起。
- 构造时创建候选生成器、图像生成器、分类器、聚类器和绘图器。

### 6.2 第 74～80 行：完整抓取检测

```cpp
std::vector<std::unique_ptr<candidate::Hand>> detectGrasps(
    const util::Cloud &cloud);
```

- 输入：只读点云引用。
- 输出：按最终结果顺序排列的 `Hand` 独占指针列表。
- `const util::Cloud &` 表示这个主检测接口不应直接修改点云。
- 返回的 `unique_ptr` 所有权由调用方接收。
- 实现：`grasp_detector.cpp` 第 192 行起。

主流程包含候选生成、几何过滤、描述子生成、分类、选择、聚类和排序。

### 6.3 第 82～86 行：点云预处理

```cpp
void preprocessPointCloud(util::Cloud &cloud);
```

- 输入是可变引用。
- 不返回新对象，预处理结果写回 `cloud`。
- 具体操作由 `CandidatesGenerator::preprocessPointCloud()` 完成。
- 实现：`grasp_detector.cpp` 第 331 行。

可执行操作由配置控制，常见包括体素化、去离群点、法向估计和采样。

### 6.4 第 88～97 行：工作空间过滤

```cpp
std::vector<std::unique_ptr<candidate::HandSet>> filterGraspsWorkspace(
    std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    const std::vector<double> &workspace) const;
```

- 输入候选集合为非常量引用，因为函数会移动保留下来的 `unique_ptr`。
- `workspace` 期望包含六个边界：`xmin xmax ymin ymax zmin zmax`。
- `const` 成员限定表示函数不修改 `GraspDetector` 成员。
- 检查夹爪开口宽度和夹爪关键点是否位于空间范围内。
- 实现：`grasp_detector.cpp` 第 335 行。

头文件注释中 `thresh_rad` 是复制粘贴遗留描述；本函数没有 `thresh_rad` 参数，实际只使用 `workspace` 和类内开口宽度参数。

### 6.5 第 99～108 行：接近方向过滤

```cpp
std::vector<std::unique_ptr<candidate::HandSet>> filterGraspsDirection(
    std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    const Eigen::Vector3d &direction, const double thresh_rad);
```

- 按抓取 `approach` 向量与目标 `direction` 的夹角过滤。
- `thresh_rad` 是最大允许夹角，单位弧度。
- 输入集合为非常量引用，输出时移动保留的候选集合。
- 该成员函数没有 `const` 限定，但实现没有直接改写配置字段。
- 实现：`grasp_detector.cpp` 第 423 行。

当前实现通过 `acos(direction.transpose() * hand->getApproach())` 求角度，因此调用方应提供单位方向向量。

### 6.6 第 110～116 行：生成候选

```cpp
std::vector<std::unique_ptr<candidate::HandSet>> generateGraspCandidates(
    const util::Cloud &cloud);
```

- 只生成 `HandSet` 候选集合。
- 不执行分类、最终选择或聚类。
- 输入点云为只读引用。
- 实现直接委托 `CandidatesGenerator::generateGraspCandidateSets()`。
- 实现：`grasp_detector.cpp` 第 401 行。

函数名是复数 `Candidates`，但返回结构仍按局部邻域分组，而不是扁平的 `Hand` 列表。

### 6.7 第 118～128 行：创建抓取图像

```cpp
bool createGraspImages(
    util::Cloud &cloud,
    std::vector<std::unique_ptr<candidate::Hand>> &hands_out,
    std::vector<std::unique_ptr<cv::Mat>> &images_out);
```

- 输入点云是可变引用。
- `hands_out` 输出描述图像对应的抓取对象。
- `images_out` 输出 OpenCV 图像。
- `hands_out[i]` 与 `images_out[i]` 必须按索引对应。
- 返回 `false` 表示输入点云为空或未生成候选；当前实现过滤后为空时仍可能返回 `true`，调用方应检查输出容器。
- 实现：`grasp_detector.cpp` 第 458 行。

它执行候选生成、过滤和图像创建，但不执行分类。

### 6.8 第 130～138 行：评估 ground truth

```cpp
std::vector<int> evalGroundTruth(
    const util::Cloud &cloud_gt,
    std::vector<std::unique_ptr<candidate::Hand>> &hands);
```

- 在 ground-truth 点云上重新评估给定抓取。
- 返回每个抓取的整数标签。
- `cloud_gt` 是只读引用。
- `hands` 是可变引用，传给候选生成器重新评估。
- 主要用于标注、训练或评估流程。
- 实现：`grasp_detector.cpp` 第 523 行。

### 6.9 第 140～150 行：按分数裁剪候选

```cpp
std::vector<std::unique_ptr<candidate::Hand>> pruneGraspCandidates(
    const util::Cloud &cloud,
    const std::vector<std::unique_ptr<candidate::HandSet>> &hand_set_list,
    double min_score);
```

- 候选集合是常量引用，不转移集合所有权。
- 为候选生成描述图像并分类。
- 只保留分数严格大于 `min_score` 的抓取。
- 实现：`grasp_detector.cpp` 第 527 行。
- 与 `detectGrasps()` 的区别：这里按分数阈值筛选，主流程按 `num_selected_` 选择高分结果。

### 6.10 第 152～158 行：选择最高分抓取

```cpp
std::vector<std::unique_ptr<candidate::Hand>> selectGrasps(
    std::vector<std::unique_ptr<candidate::Hand>> &hands) const;
```

- 最多保留 `num_selected_` 个抓取。
- 使用 `std::partial_sort` 找到高分前缀。
- 通过移动 `unique_ptr` 把对象交给返回值。
- 实现：`grasp_detector.cpp` 第 405 行。

输入是非常量引用，因为选中的对象会从输入容器移动出去。

### 6.11 第 160～170 行：分数比较器

```cpp
static bool isScoreGreater(const std::unique_ptr<candidate::Hand> &hand1,
                           const std::unique_ptr<candidate::Hand> &hand2) {
  return hand1->getScore() > hand2->getScore();
}
```

- `static` 表示它属于类，而不是某个 `GraspDetector` 实例。
- `inline` 隐含在类内定义中，允许多个翻译单元包含该头文件。
- 比较两个抓取分数，分数高者排在前面。
- 被 `std::partial_sort` 和 `std::sort` 使用。
- `hand1`、`hand2` 是常量引用，不复制 `unique_ptr`，也不改变抓取。

### 6.12 第 172～178 行：取得搜索参数

```cpp
const candidate::HandSearch::Parameters &getHandSearchParameters() {
  return candidates_generator_->getHandSearchParams();
}
```

- 返回手爪搜索参数的常量引用。
- 调用方只借用对象，不获得所有权。
- 当前 getter 没有写 `const`，所以不能通过 `const GraspDetector` 调用，这是接口设计上的限制。
- 返回的实际参数存放在候选生成器内部。

实现写在头文件中，因此没有对应 `.cpp` 函数体。

### 6.13 第 180～186 行：取得图像几何参数

```cpp
const descriptor::ImageGeometry &getImageGeometry() const {
  return image_generator_->getImageGeometry();
}
```

- 返回图像生成器内部的图像几何参数常量引用。
- getter 本身是 `const`，可通过常量检测器调用。
- 调用方不获得 `ImageGeometry` 所有权。
- 实现写在头文件中。

## 7. private 辅助函数（第 188～192 行）

```cpp
private:
  void printStdVector(const std::vector<int> &v, const std::string &name) const;

  void printStdVector(const std::vector<double> &v,
                      const std::string &name) const;
```

两个函数按参数元素类型重载：

- `vector<int>` 用 `%d` 打印。
- `vector<double>` 用 `%3.2f` 打印。
- `name` 是输出标签。
- `const` 成员限定表示只读检测器状态。
- 仅用于构造函数打印参数，调用方不能访问。
- 实现：`grasp_detector.cpp` 第 554～570 行。

## 8. 成员变量（第 194～225 行）

### 8.1 算法组件（第 194～198 行）

```cpp
std::unique_ptr<candidate::CandidatesGenerator> candidates_generator_;
std::unique_ptr<descriptor::ImageGenerator> image_generator_;
std::unique_ptr<Clustering> clustering_;
std::unique_ptr<util::Plot> plotter_;
std::shared_ptr<net::Classifier> classifier_;
```

| 字段 | 所有权 | 创建位置 | 用途 |
|---|---|---|---|
| `candidates_generator_` | 独占 | `.cpp` 构造函数第 87～88 行 | 点云预处理、候选搜索 |
| `image_generator_` | 独占 | `.cpp` 第 153～155 行 | 生成抓取描述图像 |
| `clustering_` | 独占 | `.cpp` 第 177～179 行 | 合并相近抓取 |
| `plotter_` | 独占 | `.cpp` 第 188～189 行 | 调试可视化 |
| `classifier_` | 共享 | 条件创建于 `.cpp` 第 133～138 行 | 分类评分 |

`unique_ptr` 表示检测器拥有组件唯一所有权。`shared_ptr` 表示分类器可以被多个对象共享，或者与工厂返回的智能指针保持共享生命周期。

### 8.2 分类参数（第 200～203 行）

```cpp
double min_score_;
bool create_image_batches_;
```

- `min_score_`：最低分类分数语义。当前构造函数读取配置，但 `detectGrasps()` 不使用该字段；`pruneGraspCandidates()` 使用调用方传入的 `min_score` 参数。
- `create_image_batches_`：注释描述为是否分批创建图像，但当前 `.cpp` 未初始化、未读取、未使用它。它是遗留字段或未完成功能。

### 8.3 绘图参数（第 205～212 行）

```cpp
bool plot_normals_;
bool plot_samples_;
bool plot_candidates_;
bool plot_filtered_candidates_;
bool plot_valid_grasps_;
bool plot_clustered_grasps_;
bool plot_selected_grasps_;
```

这些字段由构造函数读取配置：

| 字段 | 配置键 | 默认值 | 使用位置 |
|---|---|---:|---|
| `plot_normals_` | `plot_normals` | `false` | `detectGrasps`、`createGraspImages` |
| `plot_samples_` | `plot_samples` | `true` | `detectGrasps`、`createGraspImages` |
| `plot_candidates_` | `plot_candidates` | `false` | `detectGrasps` |
| `plot_filtered_candidates_` | `plot_filtered_candidates` | `false` | 两个主候选流程 |
| `plot_valid_grasps_` | `plot_valid_grasps` | `false` | `detectGrasps` |
| `plot_clustered_grasps_` | `plot_clustered_grasps` | `false` | `detectGrasps` |
| `plot_selected_grasps_` | `plot_selected_grasps` | `false` | `detectGrasps` |

绘图调用通过 `plotter_` 委托给 `include/gpd/util/plot.h`。

### 8.4 过滤参数（第 214～222 行）

```cpp
bool cluster_grasps_;
double min_aperture_;
double max_aperture_;
std::vector<double> workspace_grasps_;
bool filter_approach_direction_;
Eigen::Vector3d direction_;
double thresh_rad_;
```

| 字段 | 配置键 | 默认值 | 用途 |
|---|---|---:|---|
| `cluster_grasps_` | 无直接配置键 | `min_inliers > 0` | 是否执行聚类 |
| `min_aperture_` | `min_aperture` | `0.0` | 最小抓取开口 |
| `max_aperture_` | `max_aperture` | `0.085` | 最大抓取开口 |
| `workspace_grasps_` | `workspace_grasps` | `-1 1 -1 1 -1 1` | 完整夹爪姿态工作空间 |
| `filter_approach_direction_` | `filter_approach_direction` | `false` | 是否启用方向过滤 |
| `direction_` | `direction` | `1 0 0` | 目标接近方向 |
| `thresh_rad_` | `thresh_rad` | `2.3` | 允许的最大夹角 |

`workspace_grasps_` 不是候选搜索阶段的 `workspace_`。前者检查候选夹爪的关键点，后者限制点云采样和候选生成区域。

### 8.5 选择参数（第 224～225 行）

```cpp
int num_selected_;  ///< the number of selected grasps
```

由配置键 `num_selected` 初始化，默认 `100`。`selectGrasps()` 使用它计算要保留的高分抓取数量。

## 9. 头文件声明和实现对照

| 头文件声明 | 实现位置 | 下游模块 |
|---|---|---|
| `GraspDetector(...)` | `grasp_detector.cpp:5` | `ConfigFile`、几何、候选、图像、分类、聚类 |
| `detectGrasps(...)` | `grasp_detector.cpp:192` | 候选、过滤、描述子、分类、排序 |
| `preprocessPointCloud(...)` | `grasp_detector.cpp:331` | `CandidatesGenerator` |
| `filterGraspsWorkspace(...)` | `grasp_detector.cpp:335` | `Hand`、`HandGeometry` |
| `filterGraspsDirection(...)` | `grasp_detector.cpp:423` | `Hand`、Eigen |
| `generateGraspCandidates(...)` | `grasp_detector.cpp:401` | `CandidatesGenerator` |
| `createGraspImages(...)` | `grasp_detector.cpp:458` | `ImageGenerator` |
| `evalGroundTruth(...)` | `grasp_detector.cpp:523` | `CandidatesGenerator` |
| `pruneGraspCandidates(...)` | `grasp_detector.cpp:527` | `ImageGenerator`、`Classifier` |
| `selectGrasps(...)` | `grasp_detector.cpp:405` | `std::partial_sort` |
| `isScoreGreater(...)` | 头文件内联定义 | `std::sort`、`std::partial_sort` |
| `getHandSearchParameters()` | 头文件内联定义 | `CandidatesGenerator` |
| `getImageGeometry()` | 头文件内联定义 | `ImageGenerator` |
| `printStdVector(...)` | `grasp_detector.cpp:554/563` | C 标准输出 |

## 10. 阅读时的接口风险

- `classifier_` 是条件创建的，但检测和裁剪接口没有声明“分类器可选”；调用前必须确认模型配置有效。
- `getHandSearchParameters()` 缺少尾部 `const`，与 `getImageGeometry()` 的接口风格不一致。
- `create_image_batches_` 已声明但没有在当前实现中使用。
- `filterGraspsWorkspace()` 的 Doxygen 注释包含不属于该函数的 `thresh_rad` 描述。
- 返回容器中的 `unique_ptr` 表示所有权转移；调用方不能复制这些指针，只能移动或通过引用访问对象。
- `workspace`、`direction` 等参数的长度和数值范围由调用方/配置保证，当前类接口没有显式校验。

本文解释公共声明和它们与实现的关系，不修改头文件行为。
