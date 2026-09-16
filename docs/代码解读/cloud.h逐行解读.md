# `cloud.h` 逐行解读

- 头文件：[include/gpd/util/cloud.h](../../include/gpd/util/cloud.h)
- 对应实现：[src/gpd/util/cloud.cpp](../../src/gpd/util/cloud.cpp)
- 实现解读：[cloud.cpp 逐行解读](./cloud.cpp逐行解读.md)
- 主流程解读：[grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)
- 配置解读：[eigen_params.cfg 逐行解读](./eigen_params.cfg逐行解读.md)

> 行号按当前头文件记录。头文件后续变化后，优先按类型、函数名和成员名定位。

## 1. 文件职责

`gpd::util::Cloud` 是 GPD 的点云数据容器。它不只保存一份 PCL 点云，还同步管理：

```text
原始点云 cloud_original_
处理点云 cloud_processed_
相机来源 camera_source_
相机视点 view_points_
表面法向 normals_
采样点 samples_
采样索引 sample_indices_
```

核心设计：

- `cloud_original_`：保留输入点云，主要用于显示和结果关联。
- `cloud_processed_`：经过 NaN 清理、工作空间裁剪、体素化等处理，供搜索使用。
- `camera_source_`：记录每个点由哪些相机看到。
- `view_points_`：记录相机原点，用于法向朝向修正。
- `normals_`：保存与处理点云对应的法向。
- `samples_` 或 `sample_indices_`：保存候选搜索起点。

典型数据流：

```text
PCD / 内存点云
  -> Cloud 构造
  -> removeNans
  -> filterWorkspace
  -> voxelizeCloud
  -> calculateNormals
  -> sampleAbovePlane（可选）
  -> subsample
  -> HandSearch / ImageGenerator
```

## 2. 第 1～30 行：许可证

第 1～30 行是 BSD License。它不参与运行逻辑。修改或分发该文件时，应保留版权、许可条件和免责声明。

## 3. 第 32～33、393 行：头文件保护

```cpp
#ifndef CLOUD_H_
#define CLOUD_H_
```

防止同一编译单元重复包含 `cloud.h`。

文件末尾：

```cpp
#endif /* CLOUD_H_ */
```

关闭保护。

## 4. 第 35～59 行：依赖和类型别名

### 4.1 第 35～39 行：标准库

```cpp
#include <math.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <vector>
```

- `<math.h>`：数学函数。
- `<algorithm>`：随机、排序等算法依赖。
- `<fstream>`：法向文件读写。
- `<iostream>`：状态和错误输出。
- `<vector>`：采样索引、相机索引等容器。

### 4.2 第 41 行：Eigen

```cpp
#include <Eigen/Dense>
```

提供 `MatrixXi`、`Matrix3Xd`、`Vector3i`、`Vector4i` 等矩阵类型。

### 4.3 第 43～52 行：PCL

```cpp
#include <pcl/features/integral_image_normal.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/normal_refinement.h>
#include <pcl/filters/random_sample.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/search/impl/kdtree.hpp>
```

用途：

- 有组织点云法向：积分图像法向估计。
- 无组织点云法向：OpenMP 法向估计。
- 法向细化：`NormalRefinement`。
- 均匀抽样：`RandomSample`。
- 读取 PCD/PLY。
- 点云和点类型。
- KD 树邻域搜索。

### 4.4 第 54～57 行：可选 PCL GPU

```cpp
#if defined(USE_PCL_GPU)
#include <pcl/gpu/containers/device_array.hpp>
#include <pcl/gpu/features/features.hpp>
#endif
```

只有 CMake 定义 `USE_PCL_GPU` 时，才包含 GPU 法向估计依赖。对应实现是 `calculateNormalsGPU()`。

### 4.5 第 59 行：项目 Eigen 工具

```cpp
#include <gpd/util/eigen_utils.h>
```

主要用于矩阵切片和向量取整，例如体素坐标计算、样本筛选。

## 5. 第 61～67 行：命名空间和 PCL 类型别名

```cpp
namespace gpd {
namespace util {

typedef pcl::PointCloud<pcl::PointXYZ> PointCloudXYZ;
typedef pcl::PointCloud<pcl::PointXYZRGBA> PointCloudRGB;
typedef pcl::PointCloud<pcl::PointNormal> PointCloudPointNormal;
typedef pcl::PointCloud<pcl::Normal> PointCloudNormal;
```

完整名称是 `gpd::util::Cloud`。

别名：

| 别名 | 实际类型 | 用途 |
|---|---|---|
| `PointCloudXYZ` | `pcl::PointCloud<pcl::PointXYZ>` | GPU 临时 XYZ 点云 |
| `PointCloudRGB` | `pcl::PointCloud<pcl::PointXYZRGBA>` | GPD 主点云类型 |
| `PointCloudPointNormal` | `pcl::PointCloud<pcl::PointNormal>` | 输入带法向点云 |
| `PointCloudNormal` | `pcl::PointCloud<pcl::Normal>` | 法向结果 |

主点云使用 `PointXYZRGBA`，即使多数算法只使用 XYZ，也保留颜色字段。

## 6. 第 69～77 行：类说明

```cpp
/**
 * \brief Multi-view point cloud
 *
 * Stores and processes a point cloud that has been observed from one or
 * multiple camera view points. The raw point cloud is stored in
 * `cloud_original_` and the processed point cloud in `cloud_processed_`.
 */
class Cloud {
```

类注释强调多视角支持。多视角不是简单把点云拼接在一起，还需要维护：

```text
点 -> 相机来源
相机编号 -> 相机视点
```

法向估计和法向方向修正都依赖这两类信息。

## 7. public 内嵌比较器（第 79～122 行）

### 7.1 第 80～100 行：`UniqueVectorComparator`

```cpp
struct UniqueVectorComparator {
  bool operator()(const Eigen::Vector3i &a,
                  const Eigen::Vector3i &b) {
    for (int i = 0; i < a.size(); i++) {
      if (a(i) != b(i)) {
        return a(i) < b(i);
      }
    }

    return false;
  }
};
```

这是三维整数向量的字典序比较器：

1. 比较 X。
2. X 相同则比较 Y。
3. X、Y 相同则比较 Z。
4. 三个元素都相同返回 `false`。

它满足 `std::set` 需要的严格弱序关系，可用于按三维体素坐标去重。当前 `cloud.cpp` 的 `voxelizeCloud()` 实际使用的是四维比较器；该三维比较器保留在公共接口中。

### 7.2 第 102～122 行：`UniqueVector4First3Comparator`

```cpp
struct UniqueVector4First3Comparator {
  bool operator()(const Eigen::Vector4i &a,
                  const Eigen::Vector4i &b) {
    for (int i = 0; i < a.size() - 1; i++) {
      if (a(i) != b(i)) {
        return true;
      }
    }

    return false;
  }
};
```

注释意图：比较 `Vector4i` 的前 3 个元素，忽略第 4 个元素。第 4 个元素在体素化代码中保存原始点索引。

**源码现状注意：** 当前实现返回 `true`，而不是像字典序比较器一样返回 `a(i) < b(i)`。例如两个向量的第一个不同元素上，无论 `a(i)` 大小，都返回 `true`。这不满足严格弱序要求，理论上可能使 `std::set` 行为未定义或结果异常。本文只记录现状，不修改它。

## 8. 构造函数声明（第 124～184 行）

### 8.1 第 124～127 行：默认构造

```cpp
Cloud();
```

创建空点云，并初始化：

- 一个原点相机视点。
- 空采样矩阵。
- 空采样索引。
- 空法向矩阵。

实现：`cloud.cpp` 第 11～18 行。

### 8.2 第 129～137 行：RGBA 点云 + 来源矩阵

```cpp
Cloud(const PointCloudRGB::Ptr &cloud,
      const Eigen::MatrixXi &camera_source,
      const Eigen::Matrix3Xd &view_points);
```

输入约定：

- 点云大小为 `n`。
- `camera_source` 尺寸为 `k × n`。
- `view_points` 尺寸为 `3 × k`。

每个矩阵元素：

```text
camera_source(i,j) = 1：点 j 被相机 i 看到
camera_source(i,j) = 0：点 j 不属于相机 i
```

实现会复制输入点云，原始和处理点云各持有一份内容。

### 8.3 第 139～148 行：PointNormal 点云 + 来源矩阵

```cpp
Cloud(const PointCloudPointNormal::Ptr &cloud,
      const Eigen::MatrixXi &camera_source,
      const Eigen::Matrix3Xd &view_points);
```

与上一个构造函数类似，但输入点本身带法向。当前实现复制点 XYZRGBA 内容，却没有从 `PointNormal` 中提取法向到 `normals_`；`normals_` 保持空矩阵，后续仍可能重新估计法向。

### 8.4 第 150～157 行：两相机 RGBA 点云

```cpp
Cloud(const PointCloudRGB::Ptr &cloud, int size_left_cloud,
      const Eigen::Matrix3Xd &view_points);
```

把一个拼接点云按前 `size_left_cloud` 个点属于左相机、剩余点属于右相机，自动生成 `2 × n` 来源矩阵。

特殊值：`size_left_cloud == 0` 时按单相机处理。

### 8.5 第 159～166 行：两相机 PointNormal 点云

```cpp
Cloud(const PointCloudPointNormal::Ptr &cloud, int size_left_cloud,
      const Eigen::Matrix3Xd &view_points);
```

除输入点类型和法向提取外，逻辑与上一构造函数相同。实现会从每个 `PointNormal` 的 `normal_x/y/z` 填充 `normals_`。

### 8.6 第 168～173 行：单文件构造

```cpp
Cloud(const std::string &filename,
      const Eigen::Matrix3Xd &view_points);
```

支持 `.pcd` 和 `.ply`。读取成功后：

- `cloud_processed_` 指向读取结果。
- `cloud_original_` 与它共享同一个 PCL 智能指针。
- 所有点标记为来自一个相机。

实现：`cloud.cpp` 第 106～118 行。

### 8.7 第 175～184 行：双文件构造

```cpp
Cloud(const std::string &filename_left,
      const std::string &filename_right,
      const Eigen::Matrix3Xd &view_points);
```

读取左右两个点云，拼接为一个处理点云，并按左右文件顺序生成两行相机来源矩阵。

前提：左右点云已经处于同一坐标系。该构造函数本身不执行配准或坐标变换。

## 9. 点云清理和预处理接口（第 186～250 行）

### 9.1 第 186～194 行：NaN 和统计离群点

```cpp
void removeNans();
void removeStatisticalOutliers();
```

- `removeNans()`：从处理点云删除 NaN 点。
- `removeStatisticalOutliers()`：固定 `MeanK=50`、标准差倍数 `1.0` 的统计离群点滤波。

两者只作用于 `cloud_processed_`，不直接修改 `cloud_original_`。实现：`.cpp` 第 154～174 行。

### 9.2 第 196 行：法向细化

```cpp
void refineNormals(int k = 10);
```

使用每个点的 k 近邻，对现有 `normals_` 做 PCL 法向细化。默认 `k=10`。调用前应已有法向和有效处理点云。

实现：`.cpp` 第 176～204 行。

### 9.3 第 198～204 行：点云工作空间过滤

```cpp
void filterWorkspace(const std::vector<double> &workspace);
```

`workspace` 格式：

```text
[xmin, xmax, ymin, ymax, zmin, zmax]
```

实现同时处理：

- `sample_indices_`
- `samples_`
- `cloud_processed_`
- `normals_`
- `camera_source_`

`cloud_original_` 不裁剪。

### 9.4 第 206～211 行：只过滤样本

```cpp
void filterSamples(const std::vector<double> &workspace);
```

只筛选 `samples_`，不改变处理点云、法向或来源矩阵。主要适合已经有样本点、只想限制搜索起点的场景。

### 9.5 第 213～218 行：体素化

```cpp
void voxelizeCloud(float cell_size);
```

把处理点云映射到体素网格，每个体素保留一个代表点，并同步生成：

- 体素代表点。
- 代表点相机来源。
- 代表点平均法向（如果已有法向）。

原始点云不变。

### 9.6 第 220～236 行：三种采样方式

```cpp
void subsampleUniformly(int num_samples);
void subsampleSamples(int num_samples);
void subsampleSampleIndices(int num_samples);
```

- `subsampleUniformly`：从处理点云随机抽点，结果存为索引。
- `subsampleSamples`：从已有 `samples_` 随机选择样本。
- `subsampleSampleIndices`：从已有索引随机选择索引。

### 9.7 第 238～250 行：平面上方和统一采样入口

```cpp
void sampleAbovePlane();
void subsample(int num_samples);
```

- `sampleAbovePlane()`：用 RANSAC 找支撑平面，把非平面点保存为样本索引。
- `subsample()`：根据当前已有数据自动选择抽样方式：优先 `samples_`，其次 `sample_indices_`，否则从处理点云均匀抽样。

## 10. 法向接口（第 252～280 行）

### 10.1 第 252～258 行：统一法向入口

```cpp
void calculateNormals(int num_threads, double radius);
```

根据点云是否有组织以及编译宏选择实现：

```text
USE_PCL_GPU       -> calculateNormalsGPU()
无 GPU 且 organized -> calculateNormalsOrganized()
无 GPU 且 unorganized -> calculateNormalsOMP()
```

计算结束后自动调用 `reverseNormals()`，使法向朝向至少一个可见相机。

### 10.2 第 260～263 行：有组织点云

```cpp
void calculateNormalsOrganized();
```

使用 PCL `IntegralImageNormalEstimation`。有组织点云通常来自深度图，保留二维行列结构。

### 10.3 第 265～270 行：无组织点云

```cpp
void calculateNormalsOMP(int num_threads, double radius);
```

使用 PCL `NormalEstimationOMP`，按相机来源分组计算，每个相机使用自己的视点。

### 10.4 第 272～274 行：GPU 条件接口

```cpp
#if defined(USE_PCL_GPU)
void calculateNormalsGPU();
#endif
```

只有启用 `USE_PCL_GPU` 时，类接口才声明该函数。调用方不能在普通 CPU 构建中直接调用它。

### 10.5 第 276～286 行：法向方向和文件读取

```cpp
void reverseNormals();
void setNormalsFromFile(const std::string &filename);
```

- `reverseNormals()`：依据相机视点和来源矩阵翻转背向相机的法向。
- `setNormalsFromFile()`：读取逗号分隔的 CSV 法向。

### 10.6 第 288～294 行：写出法向

```cpp
void writeNormalsToFile(const std::string &filename,
                        const Eigen::Matrix3Xd &normals);
```

把 3×n 矩阵按每行 `x,y,z` 写入文本文件。该函数不自动更新成员 `normals_`。

## 11. getter 和 setter（第 296～373 行）

### 11.1 第 296～300 行：相机来源

```cpp
const Eigen::MatrixXi &getCameraSource() const;
```

返回 `k × n` 来源矩阵常量引用。调用方只借用，不获得所有权。

### 11.2 第 302～314 行：处理/原始点云

```cpp
const PointCloudRGB::Ptr &getCloudProcessed() const;
const PointCloudRGB::Ptr &getCloudOriginal() const;
```

返回 PCL 智能指针的常量引用。注意：这是“不能替换智能指针引用”的限制，不等于底层点云对象绝对不可修改；若调用方取得 `Ptr`，仍需遵守接口语义。

### 11.3 第 316～332 行：采样和法向

```cpp
const std::vector<int> &getSampleIndices() const;
const Eigen::Matrix3Xd &getNormals() const;
const Eigen::Matrix3Xd &getSamples() const;
```

维度约定：

- `sample_indices_`：长度 n。
- `normals_`：3×n，与处理点云点数对应。
- `samples_`：3×n，列表示采样点。

### 11.4 第 334～352 行：设置采样和法向

```cpp
void setSampleIndices(const std::vector<int> &sampleIndices);
void setSamples(const Eigen::Matrix3Xd &samples);
void setNormals(const Eigen::Matrix3Xd &normals);
```

- `setSampleIndices`：头文件内联复制索引。
- `setSamples`：在 `.cpp` 中直接赋值。
- `setNormals`：头文件内联直接赋值。

这些 setter 不检查列数是否与处理点云一致，也不自动清理另一种采样表示。

### 11.5 第 354～365 行：相机视点

```cpp
const Eigen::Matrix3Xd &getViewPoints() const;
void setViewPoints(const Eigen::Matrix3Xd &view_points);
```

视点矩阵维度为 `3 × k`。修改视点后，已有法向不会自动重新计算或重新翻转；若视点发生变化，应重新计算/修正法向。

### 11.6 第 368～373 行：文件加载

```cpp
PointCloudRGB::Ptr loadPointCloudFromFile(
    const std::string &filename) const;
```

按扩展名加载 PCD 或 PLY。函数只返回新点云，不修改 `Cloud` 成员，因此是 `const` 成员函数。

## 12. private 成员（第 375～388 行）

### 12.1 第 375～376 行：相机来源转换

```cpp
std::vector<std::vector<int>> convertCameraSourceMatrixToLists();
```

把 `k × n` 矩阵转换成每个相机对应的点索引列表，供法向估计使用。当前实现遇到一个点被多个相机标记时，加入第一个匹配相机后 `break`，不真正支持一个点属于多个相机。

### 12.2 第 378～380 行：点云指针

```cpp
PointCloudRGB::Ptr cloud_processed_;
PointCloudRGB::Ptr cloud_original_;
```

两个 PCL 共享指针。不同构造函数的共享关系不同：

- 普通内存构造：原始和处理点云是两份内容。
- 单文件/双文件构造：当前实现让两者指向同一个智能指针对象；后续对处理点云的原地修改也会影响“原始”指针看到的内容。

这是使用时必须注意的事实。

### 12.3 第 381～384 行：多视角元数据

```cpp
Eigen::MatrixXi camera_source_;
Eigen::Matrix3Xd normals_;
Eigen::Matrix3Xd view_points_;
```

- `camera_source_`：相机×点的二值矩阵。
- `normals_`：3×点法向。
- `view_points_`：3×相机视点。

点云过滤、体素化必须同步更新前三者，否则索引会错位。

### 12.4 第 386～387 行：采样状态

```cpp
std::vector<int> sample_indices_;
Eigen::Matrix3Xd samples_;
```

类允许两种采样表示：

- 直接保存处理点云索引。
- 直接保存 3D 采样坐标。

`subsample()` 优先使用 `samples_`，这会影响搜索器最终选择哪种输入。

## 13. 接口和实现映射

| 头文件接口 | 实现位置 |
|---|---|
| `Cloud()` | `cloud.cpp:11` |
| RGBA + 来源矩阵构造 | `cloud.cpp:20` |
| PointNormal + 来源矩阵构造 | `cloud.cpp:35` |
| 两相机 PointNormal 构造 | `cloud.cpp:50` |
| 两相机 RGBA 构造 | `cloud.cpp:82` |
| 单文件构造 | `cloud.cpp:106` |
| 双文件构造 | `cloud.cpp:120` |
| `removeNans()` | `cloud.cpp:154` |
| `removeStatisticalOutliers()` | `cloud.cpp:166` |
| `refineNormals()` | `cloud.cpp:176` |
| `filterWorkspace()` | `cloud.cpp:206` |
| `filterSamples()` | `cloud.cpp:269` |
| `voxelizeCloud()` | `cloud.cpp:286` |
| `subsample*()` | `cloud.cpp:350～405` |
| `sampleAbovePlane()` | `cloud.cpp:407` |
| 法向文件读写 | `cloud.cpp:437～449、622～641` |
| `calculateNormals*()` | `cloud.cpp:451～570` |
| `reverseNormals()` | `cloud.cpp:573` |
| `convertCameraSourceMatrixToLists()` | `cloud.cpp:606` |
| `loadPointCloudFromFile()` | `cloud.cpp:643` |
| `setSamples()` | `cloud.cpp:662` |

## 14. 调用方阅读顺序

推荐顺序：

1. 先看 `Cloud` 成员和维度约定。
2. 看单文件构造，理解 `cloud_original_` / `cloud_processed_`。
3. 看 `filterWorkspace()`，理解索引同步。
4. 看 `voxelizeCloud()`，理解点数变化和法向聚合。
5. 看 `calculateNormals()` 分发逻辑。
6. 看 `subsample()`，理解搜索起点来源。
7. 回到 `CandidatesGenerator::preprocessPointCloud()` 看主链。
8. 最后看 `HandSearch` 如何消费 `Cloud`。

## 15. 当前实现重点风险

- `UniqueVector4First3Comparator` 当前不是标准字典序比较器，可能影响 `std::set` 体素去重。
- 多数函数不校验 `workspace` 长度、矩阵尺寸、相机来源矩阵与点数是否一致。
- 单文件和双文件构造把原始/处理点云指向同一 PCL 指针，处理操作可能改变原始数据。
- `PointNormal + 来源矩阵` 构造函数没有把输入法向复制到 `normals_`。
- `removeStatisticalOutliers()` 已声明并实现，但 `CandidatesGenerator::preprocessPointCloud()` 当前没有调用它。
- `filterWorkspace()` 对样本索引和样本坐标的处理方式不同，且实现中的索引映射需结合源码检查。
- `subsampleUniformly()` 未在本类检查请求样本数是否超过点云大小。
- `setNormalsFromFile()` 未检查文件是否打开、行数、列数和点数匹配。
- `loadPointCloudFromFile()` 只按文件名末尾 3 个字符判断扩展名，短文件名或大写扩展名需谨慎。
- `calculateNormalsGPU()` 当前实现中的下载索引逻辑需要单独验证。
- 修改 `view_points_` 后不会自动更新已有法向。

本文只解释当前头文件，不修改点云容器行为。
