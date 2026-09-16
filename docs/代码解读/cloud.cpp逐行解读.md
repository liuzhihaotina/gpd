# `cloud.cpp` 逐行解读

- 源文件：[src/gpd/util/cloud.cpp](../../src/gpd/util/cloud.cpp)
- 对应头文件：[include/gpd/util/cloud.h](../../include/gpd/util/cloud.h)
- 头文件解读：[cloud.h 逐行解读](./cloud.h逐行解读.md)
- 主流程解读：[grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)
- 配置解读：[eigen_params.cfg 逐行解读](./eigen_params.cfg逐行解读.md)

> 行号按当前源码记录。本文按连续代码块覆盖当前实现；代码后续变化后，优先按函数名定位。

## 1. 文件职责和数据流

本文件实现 `gpd::util::Cloud`：

```text
构造点云
  -> 保存原始/处理副本
  -> 维护相机来源和视点
  -> 清理、裁剪、体素化
  -> 估计/修正法向
  -> 生成搜索样本
  -> 提供给 HandSearch / ImageGenerator
```

核心不变量：处理点云第 `j` 个点对应：

- `camera_source_` 的第 `j` 列。
- `normals_` 的第 `j` 列（如果法向存在）。
- 体素化或裁剪后仍需同步更新这些索引关系。

## 2. 第 1～9 行：包含和命名空间

```cpp
#include <gpd/util/cloud.h>

#include <pcl/common/common.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>

namespace gpd {
namespace util {
```

- 第 1 行加载对应类声明。
- 第 3～6 行补充实现使用的 PCL 算法：点云复制/范围、索引提取、离群点、RANSAC 平面。
- 第 8～9 行进入与头文件一致的命名空间。
- 文件末尾第 664～665 行关闭命名空间。

## 3. 默认构造（第 11～18 行）

```cpp
Cloud::Cloud()
    : cloud_original_(new PointCloudRGB), cloud_processed_(new PointCloudRGB) {
  view_points_.resize(3, 1);
  view_points_ << 0.0, 0.0, 0.0;
  sample_indices_.resize(0);
  samples_.resize(3, 0);
  normals_.resize(3, 0);
}
```

逐行：

- 第 11～12 行创建两个空 `PointCloudRGB`。
- 第 13 行创建 `3×1` 相机视点矩阵。
- 第 14 行把默认相机放在原点。
- 第 15 行清空索引采样。
- 第 16 行创建零列采样矩阵。
- 第 17 行创建零列法向矩阵。

该构造函数没有显式初始化 `camera_source_`，因为空点云暂时没有点，也没有相机来源列。

## 4. 内存点云构造：RGBA（第 20～33 行）

```cpp
Cloud::Cloud(const PointCloudRGB::Ptr &cloud,
             const Eigen::MatrixXi &camera_source,
             const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(new PointCloudRGB),
      cloud_original_(new PointCloudRGB),
      camera_source_(camera_source),
      view_points_(view_points) {
  sample_indices_.resize(0);
  samples_.resize(3, 0);
  normals_.resize(3, 0);

  pcl::copyPointCloud(*cloud, *cloud_original_);
  *cloud_processed_ = *cloud_original_;
}
```

- 第 20～22 行接收 RGBA 点云、相机来源矩阵和相机视点。
- 第 23～26 行创建两份点云，并复制来源/视点矩阵。
- 第 27～29 行初始化为空采样和空法向。
- 第 31 行把输入点云复制到原始点云。
- 第 32 行再复制到处理点云。

这里原始和处理点云是两份独立内容。后面对 `cloud_processed_` 做原地处理，不会改输入 `cloud` 或 `cloud_original_`。

调用方必须自己保证：

```text
camera_source.rows() == view_points.cols()
camera_source.cols() == cloud->size()
```

实现没有检查这些尺寸。

## 5. 内存点云构造：PointNormal（第 35～48 行）

```cpp
Cloud::Cloud(const PointCloudPointNormal::Ptr &cloud,
             const Eigen::MatrixXi &camera_source,
             const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(new PointCloudRGB),
      cloud_original_(new PointCloudRGB),
      camera_source_(camera_source),
      view_points_(view_points) {
  sample_indices_.resize(0);
  samples_.resize(3, 0);
  normals_.resize(3, 0);

  pcl::copyPointCloud(*cloud, *cloud_original_);
  *cloud_processed_ = *cloud_original_;
}
```

结构与 RGBA 版本相同，但输入点包含法向。

**源码现状：** 第 44 行把 `normals_` 清空，第 46～47 行只复制点云坐标/颜色，没有把 `normal_x/y/z` 复制进 `normals_`。所以该构造函数的输入法向实际上没有被 Cloud 保存；后续调用 `calculateNormals()` 才会重新计算法向。

## 6. 两相机 PointNormal 构造（第 50～80 行）

```cpp
Cloud::Cloud(const PointCloudPointNormal::Ptr &cloud, int size_left_cloud,
             const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(new PointCloudRGB),
      cloud_original_(new PointCloudRGB),
      view_points_(view_points) {
```

接收已经拼接的 PointNormal 点云和左相机点数。`size_left_cloud` 用来区分左右相机点。

```cpp
  sample_indices_.resize(0);
  samples_.resize(3, 0);

  pcl::copyPointCloud(*cloud, *cloud_original_);
  *cloud_processed_ = *cloud_original_;
```

初始化采样，并复制点云。这里没有先初始化 `normals_`，因为后面会按点填满。

```cpp
  if (size_left_cloud == 0)  // one camera
  {
    camera_source_ = Eigen::MatrixXi::Ones(1, cloud->size());
  } else  // two cameras
  {
```

- `size_left_cloud == 0` 被约定为单相机。
- 否则按双相机处理。
- `view_points_` 的列数应与相机数量一致。

```cpp
    int size_right_cloud = cloud->size() - size_left_cloud;
    camera_source_ = Eigen::MatrixXi::Zero(2, cloud->size());
    camera_source_.block(0, 0, 1, size_left_cloud) =
        Eigen::MatrixXi::Ones(1, size_left_cloud);
    camera_source_.block(1, size_left_cloud, 1, size_right_cloud) =
        Eigen::MatrixXi::Ones(1, size_right_cloud);
```

生成 `2×n` 来源矩阵：

- 第 0 行前 `size_left_cloud` 列为 1。
- 第 1 行从左点云末尾开始的右点云列为 1。

该逻辑假设点云排列为：

```text
[left camera points][right camera points]
```

```cpp
  normals_.resize(3, cloud->size());
  for (int i = 0; i < cloud->size(); i++) {
    normals_.col(i) << cloud->points[i].normal_x, cloud->points[i].normal_y,
        cloud->points[i].normal_z;
  }
}
```

- 创建 `3×n` 法向矩阵。
- 从输入 PointNormal 的三个法向字段逐点复制。
- 此构造函数确实保留了输入法向。

## 7. 两相机 RGBA 构造（第 82～104 行）

```cpp
Cloud::Cloud(const PointCloudRGB::Ptr &cloud, int size_left_cloud,
             const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(cloud),
      cloud_original_(cloud),
      view_points_(view_points) {
```

与第 50 行版本区别：处理点云和原始点云直接指向输入 `cloud`，不复制。

```cpp
  sample_indices_.resize(0);
  samples_.resize(3, 0);
```

初始化采样状态，法向保持空，后续可重新计算。

第 91～103 行按 `size_left_cloud` 生成一相机或两相机来源矩阵，逻辑与前一构造函数相同。

**重要所有权/别名事实：** `cloud_processed_` 与 `cloud_original_` 共享同一个 PCL 指针。后续 `removeNans()`、`filterWorkspace()`、`voxelizeCloud()` 等修改处理点云时，原始指针看到的内容也会变化。

## 8. 单文件构造（第 106～118 行）

```cpp
Cloud::Cloud(const std::string &filename, const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(new PointCloudRGB),
      cloud_original_(new PointCloudRGB),
      view_points_(view_points) {
```

初始化两个点云和视点。

```cpp
  sample_indices_.resize(0);
  samples_.resize(3, 0);
  normals_.resize(3, 0);
  cloud_processed_ = loadPointCloudFromFile(filename);
  cloud_original_ = cloud_processed_;
```

- 初始化采样、法向。
- 加载 PCD/PLY 到处理点云。
- 让原始点云指向同一个加载结果。

因此与第 82 行构造一样，原始和处理点云共享指针，而不是两份快照。

```cpp
  camera_source_ = Eigen::MatrixXi::Ones(1, cloud_processed_->size());
  std::cout << "Loaded point cloud with " << camera_source_.cols()
            << " points \n";
```

- 所有点被标记为来自唯一相机。
- 打印点数。

## 9. 双文件构造（第 120～152 行）

```cpp
Cloud::Cloud(const std::string &filename_left,
             const std::string &filename_right,
             const Eigen::Matrix3Xd &view_points)
    : cloud_processed_(new PointCloudRGB),
      cloud_original_(new PointCloudRGB),
      view_points_(view_points) {
```

接收左右相机的两个文件和 `3×k` 视点矩阵。

```cpp
  sample_indices_.resize(0);
  samples_.resize(3, 0);
  normals_.resize(3, 0);
```

初始化空采样、法向。

```cpp
  PointCloudRGB::Ptr cloud_left(new PointCloudRGB),
      cloud_right(new PointCloudRGB);
  cloud_left = loadPointCloudFromFile(filename_left);
  cloud_right = loadPointCloudFromFile(filename_right);
```

分别加载左右点云。若文件加载失败，加载函数返回空点云，当前构造函数不在此处中止。

```cpp
  *cloud_processed_ = *cloud_left + *cloud_right;
  cloud_original_ = cloud_processed_;
```

拼接点云，顺序为左后右；原始指针再指向处理点云同一对象。

```cpp
  camera_source_ = Eigen::MatrixXi::Zero(2, cloud_processed_->size());
  camera_source_.block(0, 0, 1, cloud_left->size()) =
      Eigen::MatrixXi::Ones(1, cloud_left->size());
  camera_source_.block(1, cloud_left->size(), 1, cloud_right->size()) =
      Eigen::MatrixXi::Ones(1, cloud_right->size());
```

构造双相机来源矩阵：第 0 行对应左文件点，第 1 行对应右文件点。

**前提：** 左右点云必须已经在同一坐标系中；此函数只拼接，不做配准、外参变换或去重。

## 10. `removeNans()`（第 154～164 行）

```cpp
void Cloud::removeNans() {
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
  pcl::removeNaNFromPointCloud(*cloud_processed_, inliers->indices);
```

PCL 把非 NaN 点索引写入 `inliers->indices`。

```cpp
  if (inliers->indices.size() < cloud_processed_->size()) {
    pcl::ExtractIndices<pcl::PointXYZRGBA> eifilter(true);
    eifilter.setInputCloud(cloud_processed_);
    eifilter.setIndices(inliers);
    eifilter.filter(*cloud_processed_);
    printf("Cloud after removing NANs: %zu\n", cloud_processed_->size());
  }
}
```

只有发现点数减少时才创建 `ExtractIndices` 并原地过滤。

**源码现状风险：** 该函数只过滤 `cloud_processed_`，没有同步过滤 `camera_source_`、`normals_`、`samples_` 或 `sample_indices_`。通常它在其他元数据建立前调用，因此主流程暂时可用；若对象已经有法向/采样，再调用需谨慎。

## 11. `removeStatisticalOutliers()`（第 166～174 行）

```cpp
void Cloud::removeStatisticalOutliers() {
  pcl::StatisticalOutlierRemoval<pcl::PointXYZRGBA> sor;
  sor.setInputCloud(cloud_processed_);
  sor.setMeanK(50);
  sor.setStddevMulThresh(1.0);
  sor.filter(*cloud_processed_);
```

- 创建统计离群点滤波器。
- 输入处理点云。
- 每点使用 50 个邻居统计距离。
- 距离超过 1.0 个标准差倍数的点被过滤。
- 结果写回处理点云。

```cpp
  printf("Cloud after removing statistical outliers: %zu\n",
         cloud_processed_->size());
}
```

打印过滤后点数。

**注意：** 与 `removeNans()` 相同，没有同步更新来源矩阵、法向和采样状态。当前 `CandidatesGenerator::preprocessPointCloud()` 也没有调用该函数，`remove_outliers` 配置键目前不会触发它。

## 12. `refineNormals()`（第 176～204 行）

```cpp
void Cloud::refineNormals(int k) {
  std::vector<std::vector<int>> k_indices;
  std::vector<std::vector<float>> k_sqr_distances;
  pcl::search::KdTree<pcl::PointXYZRGBA> search;
  search.setInputCloud(cloud_processed_);
  search.nearestKSearch(*cloud_processed_, std::vector<int>(), k, k_indices,
                        k_sqr_distances);
```

- 创建每个点的近邻索引和平方距离容器。
- 用处理点云建立 KD 树。
- 为所有点搜索 `k` 个近邻。
- 第二个参数为空索引列表，表示对整个输入点云搜索。

```cpp
  pcl::PointCloud<pcl::Normal> pcl_normals;
  pcl_normals.resize(normals_.cols());
  for (int i = 0; i < normals_.cols(); i++) {
    pcl_normals.at(i).getNormalVector3fMap() = normals_.col(i).cast<float>();
  }
```

把 Eigen 的 `3×n` 法向矩阵转换为 PCL `Normal` 点云。

```cpp
  pcl::PointCloud<pcl::Normal> normals_refined;
  pcl::NormalRefinement<pcl::Normal> nr(k_indices, k_sqr_distances);
  nr.setInputCloud(pcl_normals.makeShared());
  nr.filter(normals_refined);
```

根据近邻关系执行 PCL 法向细化。

```cpp
  Eigen::MatrixXf diff =
      normals_refined.getMatrixXfMap() - pcl_normals.getMatrixXfMap();
  printf("Refining surface normals ...\n");
  printf(" mean: %.3f, max: %.3f, sum: %.3f\n", diff.mean(), diff.maxCoeff(),
         diff.sum());
```

计算细化前后差异并打印均值、最大值、总和。

```cpp
  normals_ = normals_refined.getMatrixXfMap()
                 .block(0, 0, 3, pcl_normals.size())
                 .cast<double>();
}
```

把细化后的前三行法向重新保存为 Eigen double 矩阵。

前提：`normals_.cols()` 应与处理点云点数一致；源码不检查。

## 13. `filterWorkspace()`（第 206～267 行）

### 13.1 函数入口和样本索引过滤（第 206～222 行）

```cpp
void Cloud::filterWorkspace(const std::vector<double> &workspace) {
  if (sample_indices_.size() > 0) {
    std::vector<int> indices_to_keep;
```

工作空间格式：

```text
[xmin, xmax, ymin, ymax, zmin, zmax]
```

如果存在索引采样，先筛选这些样本。

```cpp
    for (int i = 0; i < sample_indices_.size(); i++) {
      const pcl::PointXYZRGBA &p = cloud_processed_->points[sample_indices_[i]];
      if (p.x > workspace[0] && p.x < workspace[1] && p.y > workspace[2] &&
          p.y < workspace[3] && p.z > workspace[4] && p.z < workspace[5]) {
        indices_to_keep.push_back(i);
      }
    }
```

- 通过采样索引找到点。
- 使用严格不等号，恰好落在边界上的点被排除。
- 把通过的循环位置 `i` 放进 `indices_to_keep`。

**源码现状疑点：** 如果 `sample_indices_` 保存的是原始点云索引，那么这里应保留 `sample_indices_[i]`，当前代码却保存 `i`。之后 `sample_indices_` 可能从“点索引”变成“旧索引数组下标”。这会造成采样点错位，需结合调用场景验证。

```cpp
    sample_indices_ = indices_to_keep;
    std::cout << sample_indices_.size()
              << " sample indices left after workspace filtering \n";
  }
```

替换索引数组并打印保留数量。

### 13.2 坐标采样过滤（第 224～239 行）

```cpp
  if (samples_.cols() > 0) {
    std::vector<int> indices_to_keep;
    for (int i = 0; i < samples_.cols(); i++) {
      if (samples_(0, i) > workspace[0] && samples_(0, i) < workspace[1] &&
          samples_(1, i) > workspace[2] && samples_(1, i) < workspace[3] &&
          samples_(2, i) > workspace[4] && samples_(2, i) < workspace[5]) {
        indices_to_keep.push_back(i);
      }
    }
```

对 `samples_` 的每一列做 XYZ 严格边界检查，保存通过列号。

```cpp
    samples_ = EigenUtils::sliceMatrix(samples_, indices_to_keep);
    std::cout << samples_.cols()
              << " samples left after workspace filtering \n";
  }
```

用列号切片采样矩阵，打印新列数。

### 13.3 处理点云过滤（第 241～267 行）

```cpp
  std::vector<int> indices;
  for (int i = 0; i < cloud_processed_->size(); i++) {
    const pcl::PointXYZRGBA &p = cloud_processed_->points[i];
    if (p.x > workspace[0] && p.x < workspace[1] &&
        p.y > workspace[2] && p.y < workspace[3] &&
        p.z > workspace[4] && p.z < workspace[5]) {
      indices.push_back(i);
    }
  }
```

收集处理点云中位于六个边界内部的点索引。

```cpp
  Eigen::MatrixXi camera_source(camera_source_.rows(), indices.size());
  PointCloudRGB::Ptr cloud(new PointCloudRGB);
  cloud->points.resize(indices.size());
  for (int i = 0; i < indices.size(); i++) {
    camera_source.col(i) = camera_source_.col(indices[i]);
    cloud->points[i] = cloud_processed_->points[indices[i]];
  }
```

创建新的过滤后点云和来源矩阵：

- 新点云第 `i` 点来自旧点云 `indices[i]`。
- 来源矩阵同步复制旧列。

```cpp
  if (normals_.cols() > 0) {
    Eigen::Matrix3Xd normals(3, indices.size());
    for (int i = 0; i < indices.size(); i++) {
      normals.col(i) = normals_.col(indices[i]);
    }
    normals_ = normals;
  }
```

如果已有法向，同步按点索引裁剪法向。

```cpp
  cloud_processed_ = cloud;
  camera_source_ = camera_source;
}
```

替换处理点云和来源矩阵。原始点云不变（但若两者共享指针，语义上例外，见构造函数说明）。

**当前实现注意：** `sample_indices_` 的过滤发生在处理点云替换之前；若索引映射错误或原始/处理点云索引关系已经变化，后续搜索可能访问错误点。

## 14. `filterSamples()`（第 269～284 行）

```cpp
void Cloud::filterSamples(const std::vector<double> &workspace) {
  std::vector<int> indices;
  for (int i = 0; i < samples_.size(); i++) {
```

创建保留列索引。这里使用 `samples_.size()`，而不是 `samples_.cols()`；对 `3×n` 矩阵而言 `size()` 是 `3n`，这是实现风险。

```cpp
    if (samples_(0, i) > workspace[0] && samples_(0, i) < workspace[1] &&
        samples_(1, i) > workspace[2] && samples_(1, i) < workspace[3] &&
        samples_(2, i) > workspace[4] && samples_(2, i) < workspace[5]) {
      indices.push_back(i);
    }
```

按样本列做边界判断。但当 `i >= samples_.cols()` 时，列访问越界。

```cpp
  Eigen::Matrix3Xd filtered_samples(3, indices.size());
  for (int i = 0; i < indices.size(); i++) {
    filtered_samples.col(i) = samples_.col(i);
  }
  samples_ = filtered_samples;
}
```

创建新矩阵并复制列。

**源码现状疑点：** 这里复制的是 `samples_.col(i)`，没有使用保存的 `indices[i]`；即使前面的筛选正确，最终也会复制前若干列而非通过筛选的列。该函数当前不是 `CandidatesGenerator` 主预处理链使用的函数，但调用方应谨慎。

## 15. `voxelizeCloud()`（第 286～348 行）

### 15.1 建立体素和累计法向（第 286～312 行）

```cpp
void Cloud::voxelizeCloud(float cell_size) {
  pcl::PointXYZRGBA min_pt_pcl;
  pcl::PointXYZRGBA max_pt_pcl;
  pcl::getMinMax3D(*cloud_processed_, min_pt_pcl, max_pt_pcl);
  const Eigen::Vector3f min_pt = min_pt_pcl.getVector3fMap();
```

获取处理点云 XYZ 最小/最大值，但当前只使用最小点 `min_pt`。最大点变量没有后续用途。

```cpp
  std::set<Eigen::Vector4i, Cloud::UniqueVector4First3Comparator> bins;
  Eigen::Matrix3Xd avg_normals =
      Eigen::Matrix3Xd::Zero(3, cloud_processed_->size());
  Eigen::VectorXi counts = Eigen::VectorXi::Zero(cloud_processed_->size());
```

- `bins` 保存体素坐标和代表点索引。
- `avg_normals` 按原点数预分配累计法向。
- `counts` 记录每个代表索引累计了多少点。

体素坐标前三项，第四项是原始点索引。

```cpp
  for (int i = 0; i < cloud_processed_->size(); i++) {
    const Eigen::Vector3f pt = cloud_processed_->at(i).getVector3fMap();
    Eigen::Vector4i v4;
    v4.head(3) = EigenUtils::floorVector((pt - min_pt) / cell_size);
    v4(3) = i;
```

把点坐标减去最小点、除以体素边长并向下取整，得到体素编号；第 4 维记录当前点索引。

```cpp
    std::pair<std::set<Eigen::Vector4i,
                       Cloud::UniqueVector4First3Comparator>::iterator,
              bool>
        res = bins.insert(v4);
```

插入体素集合：比较器忽略第 4 维，目标是同一体素只保留一个代表点。

```cpp
    if (normals_.cols() > 0) {
      const int &idx = (*res.first)(3);
      avg_normals.col(idx) += normals_.col(i);
      counts(idx)++;
    }
  }
```

有法向时，把当前点法向累加到该体素代表索引处。

**重要风险：** `UniqueVector4First3Comparator` 当前实现不是正确的严格弱序，可能导致 `std::set` 去重结果异常；这是头文件中已记录的比较器问题。

### 15.2 生成体素点和元数据（第 314～333 行）

```cpp
  Eigen::Matrix3Xf voxels(3, bins.size());
  Eigen::Matrix3Xd normals(3, bins.size());
  Eigen::MatrixXi camera_source(camera_source_.rows(), bins.size());
```

为每个体素分配代表点、法向和相机来源。

```cpp
  int i = 0;
  std::set<Eigen::Vector4i, Cloud::UniqueVector4First3Comparator>::iterator it;

  for (it = bins.begin(); it != bins.end(); it++) {
    voxels.col(i) = min_pt + cell_size * (*it).head(3).cast<float>();
    const int &idx = (*it)(3);
```

遍历体素，把体素坐标转换回代表点位置。代表点取体素左下角 `min_pt + index * cell_size`，不是体素内点的实际平均坐标。

```cpp
    for (int j = 0; j < camera_source_.rows(); j++) {
      camera_source(j, i) = (camera_source_(j, idx) == 1) ? 1 : 0;
    }
```

复制代表点的相机来源。落入同一体素的其他点来源不会合并，只看代表索引 `idx`。

```cpp
    if (normals_.cols() > 0) {
      normals.col(i) = avg_normals.col(idx) / (double)counts(idx);
    }
    i++;
  }
```

计算体素平均法向。前提是 `counts(idx) > 0`；按当前插入逻辑代表点至少会被累计一次。

### 15.3 替换点云（第 335～348 行）

```cpp
  cloud_processed_->points.resize(voxels.cols());
  for (int i = 0; i < voxels.cols(); i++) {
    cloud_processed_->points[i].getVector3fMap() = voxels.col(i);
  }
```

把体素代表坐标写入处理点云。颜色和其他字段没有从原点复制，可能保持默认值。

```cpp
  camera_source_ = camera_source;

  if (normals_.cols() > 0) {
    normals_ = normals;
  }

  printf("Voxelized cloud: %zu\n", cloud_processed_->size());
}
```

同步来源矩阵和已有法向，打印体素后点数。原始点云不独立保留时，别名指针会看到处理结果变化。

## 16. 统一采样入口（第 350～362 行）

```cpp
void Cloud::subsample(int num_samples) {
  if (num_samples == 0) {
    return;
  }
```

请求 0 个样本时直接返回，不清空已有样本。

```cpp
  if (samples_.cols() > 0) {
    subsampleSamples(num_samples);
  } else if (sample_indices_.size() > 0) {
    subsampleSampleIndices(num_samples);
  } else {
    subsampleUniformly(num_samples);
  }
}
```

选择优先级：

1. 已有坐标样本。
2. 已有点索引。
3. 都没有时，从处理点云生成随机索引。

## 17. `subsampleUniformly()`（第 364～370 行）

```cpp
void Cloud::subsampleUniformly(int num_samples) {
  sample_indices_.resize(num_samples);
  pcl::RandomSample<pcl::PointXYZRGBA> random_sample;
  random_sample.setInputCloud(cloud_processed_);
  random_sample.setSample(num_samples);
  random_sample.filter(sample_indices_);
}
```

- 预分配索引数组。
- 创建 PCL 随机采样器。
- 设置处理点云和目标样本数。
- 将随机样本索引写入 `sample_indices_`。

当前没有检查 `num_samples` 是否大于点云大小，也没有记录随机种子；结果具有随机性。

## 18. `subsampleSamples()`（第 372～393 行）

```cpp
void Cloud::subsampleSamples(int num_samples) {
  if (num_samples == 0 || num_samples >= samples_.cols()) {
    return;
  }
```

请求 0 个或不少于现有样本数时不处理，保留全部样本。

```cpp
  std::vector<int> seq(samples_.cols());
  for (int i = 0; i < seq.size(); i++) {
    seq[i] = i;
  }
  std::random_shuffle(seq.begin(), seq.end());
```

生成列号序列并随机打乱。`std::random_shuffle` 在 C++17 已移除，而当前 CMake flags 又写了 C++17；这是构建兼容性风险。

```cpp
  Eigen::Matrix3Xd subsamples(3, num_samples);
  for (int i = 0; i < num_samples; i++) {
    subsamples.col(i) = samples_.col(seq[i]);
  }
  samples_ = subsamples;
```

按打乱后的前 `num_samples` 个列号生成新样本矩阵。

```cpp
  std::cout << "Subsampled " << samples_.cols()
            << " samples at random uniformly.\n";
}
```

打印结果数量。

## 19. `subsampleSampleIndices()`（第 395～405 行）

```cpp
void Cloud::subsampleSampleIndices(int num_samples) {
  if (sample_indices_.size() == 0 || num_samples >= sample_indices_.size()) {
    return;
  }
```

没有索引，或请求数量不少于已有数量时，保持不变。

```cpp
  std::vector<int> indices(num_samples);
  for (int i = 0; i < num_samples; i++) {
    indices[i] = sample_indices_[rand() % sample_indices_.size()];
  }
  sample_indices_ = indices;
}
```

使用 `rand()` 有放回随机抽取索引，因此可能重复同一点。与 `subsampleSamples()` 的无放回打乱不同。

当前没有检查负数 `num_samples`；转换为 vector 尺寸时可能产生异常行为。

## 20. `sampleAbovePlane()`（第 407～435 行）

```cpp
void Cloud::sampleAbovePlane() {
  double t0 = omp_get_wtime();
  printf("Sampling above plane ...\n");
```

记录耗时并打印开始信息。

```cpp
  std::vector<int> indices(0);
  pcl::SACSegmentation<pcl::PointXYZRGBA> seg;
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
```

创建 RANSAC 平面分割器、平面内点和模型系数。

```cpp
  seg.setInputCloud(cloud_processed_);
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(0.01);
  seg.segment(*inliers, *coefficients);
```

- 输入处理点云。
- 优化平面参数。
- 使用平面模型和 RANSAC。
- 点到平面距离阈值 1 cm。
- 执行分割。

```cpp
  if (inliers->indices.size() > 0) {
    pcl::ExtractIndices<pcl::PointXYZRGBA> extract;
    extract.setInputCloud(cloud_processed_);
    extract.setIndices(inliers);
    extract.setNegative(true);
    extract.filter(indices);
  }
```

找到平面时提取非平面点，因为 `setNegative(true)` 表示排除内点。

```cpp
  if (indices.size() > 0) {
    sample_indices_ = indices;
    printf(" Plane fit succeeded. %zu samples above plane.\n",
           sample_indices_.size());
  } else {
    printf(" Plane fit failed. Using entire point cloud ...\n");
  }
```

- 有非平面点：把它们作为样本索引。
- 没有：不设置索引，后续可能使用整个点云。

```cpp
  std::cout << " runtime (plane fit): " << omp_get_wtime() - t0 << "\n";
}
```

打印平面拟合耗时。

该函数只改变 `sample_indices_`，不从 `cloud_processed_` 删除桌面点。

## 21. 法向文件输出（第 437～449 行）

```cpp
void Cloud::writeNormalsToFile(const std::string &filename,
                               const Eigen::Matrix3Xd &normals) {
  std::ofstream myfile;
  myfile.open(filename.c_str());
```

打开输出文件。当前不检查打开是否成功。

```cpp
  for (int i = 0; i < normals.cols(); i++) {
    myfile << std::to_string(normals(0, i)) << ","
           << std::to_string(normals(1, i)) << ","
           << std::to_string(normals(2, i)) << "\n";
  }
```

每列输出一行 CSV：`nx,ny,nz`。

```cpp
  myfile.close();
}
```

关闭文件。函数只写参数 `normals`，不更新成员 `normals_`。

## 22. `calculateNormals()` 分发器（第 451～477 行）

```cpp
void Cloud::calculateNormals(int num_threads, double radius) {
  double t_gpu = omp_get_wtime();
  printf("Calculating surface normals ...\n");
  std::string mode;
```

记录总耗时，准备模式名称。

```cpp
#if defined(USE_PCL_GPU)
  calculateNormalsGPU();
  mode = "gpu";
#else
  if (cloud_processed_->isOrganized()) {
    calculateNormalsOrganized();
    mode = "integral images";
  } else {
    printf("num_threads: %d\n", num_threads);
    calculateNormalsOMP(num_threads, radius);
    mode = "OpenMP";
  }
#endif
```

编译期和运行期共同决定法向方法：

1. 定义 `USE_PCL_GPU`：GPU 方法优先，忽略传入 `radius`。
2. 否则处理点云有组织：积分图像法向。
3. 否则：OpenMP + KD 树半径法向。

```cpp
  t_gpu = omp_get_wtime() - t_gpu;
  printf("Calculated %zu surface normals in %3.4fs (mode: %s).\n",
         normals_.cols(), t_gpu, mode.c_str());
```

计算并打印耗时和法向数量。

```cpp
  printf("Reversing direction of normals that do not point to at least one camera "
         "...\n");
  reverseNormals();
}
```

所有 CPU/GPU/积分图像法向计算结束后，都执行相机视点方向修正。

## 23. 有组织点云法向（第 479～495 行）

```cpp
void Cloud::calculateNormalsOrganized() {
  if (!cloud_processed_->isOrganized()) {
    std::cout << "Error: point cloud is not organized!\n";
    return;
  }
```

防御性检查。调用者直接调用该函数时，非有组织点云会打印错误并保持原法向。

```cpp
  pcl::IntegralImageNormalEstimation<pcl::PointXYZRGBA, pcl::Normal> ne;
  ne.setInputCloud(cloud_processed_);
  ne.setViewPoint(view_points_(0, 0), view_points_(1, 0), view_points_(2, 0));
  ne.setNormalEstimationMethod(ne.COVARIANCE_MATRIX);
  ne.setNormalSmoothingSize(20.0f);
  ne.compute(*cloud_normals);
```

使用积分图像法向估计：

- 单一视点使用 `view_points_` 第 0 列。
- 协方差矩阵方法。
- 平滑尺寸固定为 20。
- 计算结果写入 PCL 法向点云。

```cpp
  normals_ = cloud_normals->getMatrixXfMap().cast<double>();
}
```

转成 Eigen double 矩阵。

有组织点云即使来源多相机，当前实现也只使用第一个视点。

## 24. 无组织点云法向（第 497～535 行）

```cpp
void Cloud::calculateNormalsOMP(int num_threads, double radius) {
  std::vector<std::vector<int>> indices = convertCameraSourceMatrixToLists();
```

先把来源矩阵转换为每个相机的点索引列表。

```cpp
  std::vector<PointCloudNormal::Ptr> normals_list(view_points_.cols());
  pcl::NormalEstimationOMP<pcl::PointXYZRGBA, pcl::Normal> estimator(
      num_threads);
  pcl::search::KdTree<pcl::PointXYZRGBA>::Ptr tree_ptr(
      new pcl::search::KdTree<pcl::PointXYZRGBA>);
  estimator.setInputCloud(cloud_processed_);
  estimator.setSearchMethod(tree_ptr);
  estimator.setRadiusSearch(radius);
```

- 为每个相机准备法向结果。
- 创建 OpenMP 法向估计器，使用 `num_threads`。
- 使用 KD 树。
- 设置处理点云和邻域半径。

```cpp
  pcl::IndicesPtr indices_ptr(new std::vector<int>);

  for (int i = 0; i < view_points_.cols(); i++) {
    PointCloudNormal::Ptr normals_cloud(new PointCloudNormal);
    indices_ptr->assign(indices[i].begin(), indices[i].end());
    estimator.setIndices(indices_ptr);
    estimator.setViewPoint(view_points_(0, i), view_points_(1, i),
                           view_points_(2, i));
```

每个相机：

- 创建法向结果。
- 设置该相机负责的点索引。
- 使用该相机视点定向法向。

```cpp
    double t0 = omp_get_wtime();
    estimator.compute(*normals_cloud);
    printf(" runtime(computeNormals): %3.4f\n", omp_get_wtime() - t0);
    normals_list[i] = normals_cloud;
    printf("camera: %d, #indices: %d, #normals: %d \n", i,
           (int)indices[i].size(), (int)normals_list[i]->size());
  }
```

逐相机计算并打印耗时、输入索引数和输出法向数。

```cpp
  normals_.resize(3, camera_source_.cols());

  for (int i = 0; i < normals_list.size(); i++) {
    for (int j = 0; j < normals_list[i]->size(); j++) {
      const pcl::Normal &normal = normals_list[i]->at(j);
      normals_.col(indices[i][j]) << normal.normal_x, normal.normal_y,
          normal.normal_z;
    }
  }
}
```

把每个相机的结果写回全局点索引。前提是 PCL 输出法向顺序与传入 indices 顺序一致，源码按此约定处理。

## 25. GPU 法向（第 537～571 行）

该函数只在 `USE_PCL_GPU` 定义时编译：

```cpp
#if defined(USE_PCL_GPU)
void Cloud::calculateNormalsGPU() {
```

```cpp
  std::vector<std::vector<int>> indices = convertCameraSourceMatrixToLists();
  PointCloudXYZ::Ptr cloud_xyz(new PointCloudXYZ);
  pcl::copyPointCloud(*cloud_processed_, *cloud_xyz);
  pcl::gpu::Feature::PointCloud cloud_device;
  cloud_device.upload(cloud_xyz->points);
```

- 按相机拆索引。
- 把 RGBA 点云复制成 XYZ。
- 上传到 GPU。

```cpp
  pcl::gpu::NormalEstimation ne;
  ne.setInputCloud(cloud_device);
  ne.setRadiusSearch(0.03, 2000);
```

设置固定半径 3 cm 和最多邻域点数 2000。它不使用 `calculateNormals()` 传入的 `radius`。

```cpp
  pcl::gpu::Feature::Indices indices_device;
  std::vector<pcl::PointXYZ> downloaded;
  normals_.resize(3, camera_source_.cols());
```

创建 GPU 索引、下载缓存和输出法向矩阵。

```cpp
  for (int i = 0; i < view_points_.cols(); i++) {
    const Eigen::Vector3d &view_point = view_points_.col(i);
    indices_device.upload(indices[i]);
    ne.setViewPoint(view_point(0), view_point(1), view_point(2));
    ne.setIndices(indices_device);
    ne.compute(normals_device);
    normals_device.download(downloaded);
```

逐相机上传索引、设置视点、计算并下载法向。

```cpp
    for (int j = 0; j < indices[i].size(); j++) {
      normals_.col(indices[i][j]) =
          downloaded[i].getVector3fMap().cast<double>();
    }
```

**源码现状风险：** 内层循环变量是 `j`，但读取下载数组使用 `downloaded[i]`。按通常逻辑应读取 `downloaded[j]`；当前代码可能把同一个错误索引重复写入，甚至越界。GPU 路径必须单独验证。

## 26. `reverseNormals()`（第 573～604 行）

```cpp
void Cloud::reverseNormals() {
  double t1 = omp_get_wtime();
  int c = 0;
```

记录耗时，统计翻转数量。

```cpp
  for (int i = 0; i < normals_.cols(); i++) {
    bool needs_reverse = true;

    for (int j = 0; j < view_points_.cols(); j++) {
      if (camera_source_(j, i) == 1) {
```

对每个点检查它被哪些相机看到。初始假设法向需要翻转。

```cpp
        Eigen::Vector3d cam_to_point =
            cloud_processed_->at(i).getVector3fMap().cast<double>() -
            view_points_.col(j);
```

计算从相机视点指向点的向量。

```cpp
        if (normals_.col(i).dot(cam_to_point) < 0) {
          needs_reverse = false;
          break;
        }
```

若法向与“相机到点”方向点积小于 0，说明法向朝向相机，不翻转。任一可见相机满足即可。

```cpp
      }
    }

    if (needs_reverse) {
      normals_.col(i) *= -1.0;
      c++;
    }
  }
```

没有任何可见相机，或法向对所有可见相机都背向时，翻转该法向。

```cpp
  std::cout << " reversed " << c << " normals\n";
  std::cout << " runtime (reverse normals): " << omp_get_wtime() - t1 << "\n";
}
```

打印翻转数量和耗时。

前提：`normals_`、`camera_source_`、`cloud_processed_` 点数必须一致；源码不检查。

## 27. 相机来源转换（第 606～620 行）

```cpp
std::vector<std::vector<int>> Cloud::convertCameraSourceMatrixToLists() {
  std::vector<std::vector<int>> indices(view_points_.cols());
```

创建一个列表对应一个相机视点。

```cpp
  for (int i = 0; i < camera_source_.cols(); i++) {
    for (int j = 0; j < view_points_.cols(); j++) {
      if (camera_source_(j, i) == 1) {
        indices[j].push_back(i);
        break;  // TODO: multiple cameras
      }
    }
  }
```

扫描每个点的来源矩阵列：

- 找到第一个标记为 1 的相机。
- 把点索引加入该相机列表。
- `break` 忽略同一点的其他相机来源。

注释明确当前不支持一个点同时属于多个相机。若多视角融合点带有多个来源，法向只按第一个来源计算。

```cpp
  return indices;
}
```

返回按相机分组的点索引。

## 28. 从文件读取法向（第 622～641 行）

```cpp
void Cloud::setNormalsFromFile(const std::string &filename) {
  std::ifstream in;
  in.open(filename.c_str());
  std::string line;
  normals_.resize(3, cloud_original_->size());
  int i = 0;
```

打开文件，并按原始点数预分配 `3×n` 法向矩阵。

```cpp
  while (std::getline(in, line)) {
    std::stringstream lineStream(line);
    std::string cell;
    int j = 0;

    while (std::getline(lineStream, cell, ',')) {
      normals_(i, j) = std::stod(cell);
      j++;
    }

    i++;
  }
}
```

- 每行按逗号拆分。
- 每个字段通过 `stod` 转成 double。
- 写入 `normals_(行号, 字段号)`。

**当前格式实际是按行填充矩阵：** 第 `i` 行写法向矩阵第 `i` 行，而不是通常的“第 i 个点写入一列”。如果文件每行表示一个点的 `nx,ny,nz`，则期望访问应是 `normals_(0,i)`、`normals_(1,i)`、`normals_(2,i)`；当前实现与头文件的 `3×n` 维度约定可能不一致。

风险：不检查文件打开、行数、每行字段数、点数和 `i/j` 越界；非法数字会由 `stod` 抛异常。

## 29. 加载 PCD/PLY（第 643～660 行）

```cpp
PointCloudRGB::Ptr Cloud::loadPointCloudFromFile(
    const std::string &filename) const {
  PointCloudRGB::Ptr cloud(new PointCloudRGB);
  std::string extension = filename.substr(filename.size() - 3);
  printf("extension: %s\n", extension.c_str());
```

- 创建空点云。
- 直接取文件名最后 3 个字符作为扩展名。
- 打印扩展名。

```cpp
  if (extension == "pcd" &&
      pcl::io::loadPCDFile<pcl::PointXYZRGBA>(filename, *cloud) == -1) {
    printf("Couldn't read PCD file: %s\n", filename.c_str());
    cloud->points.resize(0);
  } else if (extension == "ply" &&
             pcl::io::loadPLYFile<pcl::PointXYZRGBA>(filename, *cloud) == -1) {
    printf("Couldn't read PLY file: %s\n", filename.c_str());
    cloud->points.resize(0);
  }
```

- 扩展名为小写 `pcd` 时调用 PCL PCD 加载。
- 扩展名为小写 `ply` 时调用 PLY 加载。
- PCL 返回 -1 时清空点云并打印错误。
- 其他扩展名不报错，直接返回空点云。

```cpp
  return cloud;
}
```

返回点云指针。

风险：

- 文件名短于 3 个字符时，`substr(filename.size() - 3)` 可能出错。
- 不支持大写 `.PCD`、`.PLY`。
- 不检查文件存在和扩展名未知情况，只用返回空点云体现失败。

## 30. 设置采样矩阵（第 662 行）

```cpp
void Cloud::setSamples(const Eigen::Matrix3Xd &samples) { samples_ = samples; }
```

直接复制传入矩阵。没有检查行数是否为 3、列数是否与点云匹配，也不会清空已有 `sample_indices_`。

## 31. 为什么部分接口不在本文件中

以下短函数已直接定义在 `cloud.h` 类体内：

```text
getCameraSource
getCloudProcessed
getCloudOriginal
getSampleIndices
getNormals
getSamples
setSampleIndices
setNormals
getViewPoints
setViewPoints
```

类体内定义的成员函数隐式具有 `inline` 属性，因此调用方包含头文件后即可获得定义，不需要在 `cloud.cpp` 再写一份。

`setSamples()` 虽然同样只有一行，但声明在头文件、定义在本文件第 662 行，因此仍需要链接 `gpd_cloud`。

这些接口的逐行说明见：[cloud.h 逐行解读](./cloud.h逐行解读.md#getter-和-setter第-296373-行)。

## 32. 处理顺序和调用方关系

主检测入口通常是：

```cpp
util::Cloud cloud(pcd_filename, view_points);
detector.preprocessPointCloud(cloud);
detector.detectGrasps(cloud);
```

`CandidatesGenerator::preprocessPointCloud()` 当前调用顺序：

```text
removeNans
  -> filterWorkspace
  -> voxelizeCloud（可选）
  -> calculateNormals
  -> refineNormals（可选）
  -> sampleAbovePlane（可选）
  -> subsample
```

对应实现：`src/gpd/candidate/candidates_generator.cpp`。

因此 `Cloud` 的主要职责是提供可变点云状态；`GraspDetector` 只负责把这些操作按配置串起来。

## 33. 当前实现风险清单

- `filterWorkspace()` 的索引采样保留了循环下标，疑似应保留原索引值。
- `filterSamples()` 使用 `samples_.size()` 代替列数，并且复制列时忽略筛选索引。
- `UniqueVector4First3Comparator` 不满足标准严格弱序要求，影响体素 `std::set`。
- PointNormal 的普通来源矩阵构造没有保存输入法向。
- 单文件/双文件构造让原始和处理点云共享指针，原始数据可能被处理操作改变。
- NaN/统计离群点过滤没有同步更新法向、来源矩阵和采样状态。
- `removeStatisticalOutliers()` 当前不在主预处理链中。
- GPU 法向内层使用 `downloaded[i]`，疑似应为 `downloaded[j]`。
- GPU 法向半径固定为 0.03，忽略统一入口传入的 `radius`。
- 多相机点只归属第一个匹配相机，不支持多个来源同时参与法向估计。
- 法向文件读取的矩阵行列方向可能与 `3×n` 约定不一致。
- 多个函数不校验矩阵维度、文件内容、workspace 长度和样本数量。
- `subsampleSamples()` 使用已被 C++17 移除的 `std::random_shuffle`。
- 负采样数、空点云、空视点矩阵等异常输入缺少统一防护。

本文解释当前实现，不修改 `Cloud` 行为。
