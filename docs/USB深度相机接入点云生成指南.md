# USB 深度相机接入点云生成指南

> 目标：把你的 USB 深度相机输出的深度数据，变成 GPD 能直接使用的点云输入。
>
> 适合对象：初学者、准备把本仓库复用到自己项目的人。

---

## 1. 你现在要做的，不是“直接抓取”，而是先把点云做好

GPD 的输入是 **点云**，不是相机原始深度图，也不是彩色图。

所以你的第一阶段目标应该是：

1. USB 深度相机能正常取流
2. 能拿到深度图 / 深度帧 / 原始点云
3. 能把深度数据转换成 3D 点云
4. 能把点云保存成 `.pcd`
5. 能把这个点云送进 GPD

只要这一步通了，后面机械臂抓取才有意义。

---

## 2. 推荐的最小接入路线

对于初学者，最稳妥的路线是：

### 路线 A：先离线，后实时

1. 从相机采集一帧深度数据
2. 转换成点云
3. 保存为 `scene_xxx.pcd`
4. 手动运行 GPD
5. 确认结果正确后，再写实时程序

### 路线 B：直接实时，但程序结构仍然分层

1. 相机 SDK 获取深度帧
2. 深度转点云
3. 点云预处理
4. 构造 `util::Cloud`
5. 调用 `GraspDetector`

> 初学者推荐先走路线 A。

---

## 3. 你需要理解的几个基础概念

### 3.1 深度图

深度图的每个像素代表该像素对应点到相机的距离。

### 3.2 相机内参

你需要知道：

- 焦距 `fx`, `fy`
- 主点 `cx`, `cy`
- 图像宽高

没有内参，就没法把像素准确变成 3D 点。

### 3.3 点云

点云是由很多 3D 点组成的数据集合：

```text
x, y, z
```

如果是彩色点云，还会带 RGB 或 rgba。

### 3.4 坐标系

你至少要分清：

- 相机坐标系
- 机械臂基坐标系
- 夹爪坐标系

GPD 先在 **相机坐标系** 中输出抓取位姿，后面你还得自己做坐标变换。

---

## 4. 你的 USB 深度相机输出可能有哪些形式

不同相机 SDK 的输出形式不同，但本质上一般是下面几种：

- 原始深度图 `depth image`
- 点云 `point cloud`
- 深度 + 彩色对齐图
- 距离数组 / ushort 深度数组

不管哪种，最终都要转换成下面这种点数据：

```cpp
struct PointXYZRGBA {
  float x;
  float y;
  float z;
  uint8_t r;
  uint8_t g;
  uint8_t b;
  uint8_t a;
};
```

然后再交给 GPD。

---

## 5. 从深度图到点云的基本公式

如果你拿到的是深度图，而不是现成点云，那么常用转换公式是：

```text
Z = depth(u, v)
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
```

其中：

- `(u, v)` 是图像像素坐标
- `Z` 是该像素对应的深度值
- `fx, fy, cx, cy` 是相机内参

注意单位统一：

- 如果深度图单位是毫米，要先换成米
- GPD 里通常建议统一使用米

---

## 6. 最小程序应该长什么样

下面是你要实现的最小流程：

```text
USB 相机 SDK
   ↓
采集深度帧
   ↓
深度转点云
   ↓
滤波 / 去噪 / 裁剪
   ↓
保存 PCD（可选）
   ↓
构造 gpd::util::Cloud
   ↓
GraspDetector 检测
   ↓
输出抓取位姿
```

---

## 7. 推荐的代码组织方式

建议你自己新建一个独立小程序，而不是直接改仓库主逻辑。

例如：

```text
my_grasp_app/
  CMakeLists.txt
  src/
    main.cpp
    camera_adapter.cpp
    camera_adapter.h
```

### 你这个小程序负责什么

- 连接相机
- 获取深度帧
- 生成点云
- 调 GPD

### GPD 仓库负责什么

- 候选抓取生成
- 描述子计算
- 分类与排序

---

## 8. 最小桥接代码骨架

下面是一个“结构示意”，不是直接可复制即跑的完整工程，但足够帮你建立接入思路。

```cpp
#include <gpd/grasp_detector.h>
#include <gpd/util/cloud.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

int main() {
  // 1. 从相机 SDK 获取一帧点云
  pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGBA>);

  // TODO: 这里用你的相机 SDK 填充 cloud
  // cloud->points.push_back(...)
  // cloud->width = ...
  // cloud->height = ...
  // cloud->is_dense = false;

  // 2. 定义相机视点（相机在点云坐标系下的位置）
  Eigen::Matrix3Xd view_points(3, 1);
  view_points << 0.0, 0.0, 0.0;

  // 3. 构造 GPD 的点云容器
  gpd::util::Cloud gpd_cloud(cloud, view_points);

  // 4. 读取配置
  std::string config_file = "../cfg/eigen_params.cfg";
  gpd::GraspDetector detector(config_file);

  // 5. 预处理点云
  detector.preprocessPointCloud(gpd_cloud);

  // 6. 抓取检测
  std::vector<std::unique_ptr<gpd::candidate::Hand>> hands = detector.detectGrasps(gpd_cloud);

  // 7. 输出结果
  for (size_t i = 0; i < hands.size(); ++i) {
    const auto &hand = hands[i];
    std::cout << "grasp #" << i << " score: " << hand->getScore() << std::endl;
    std::cout << "position: " << hand->getPosition().transpose() << std::endl;
    std::cout << "approach: " << hand->getApproach().transpose() << std::endl;
  }

  return 0;
}
```

---

## 9. 这个骨架里最重要的 3 件事

### 9.1 先把点云填对

重点不是 `GraspDetector`，而是你相机输出的数据是否正确。

你需要检查：

- 点数是否正常
- 坐标单位是否正确
- 是否有大量 NAN
- 点云是否已经对齐到正确坐标系

### 9.2 `view_points` 要正确

`view_points` 表示相机视点。

在项目里，法向方向和相机视点是相关的。

如果视点错误，法向方向可能就不对，抓取结果也会受影响。

### 9.3 相机和机械臂的坐标系要分开

GPD 先只管相机坐标系中的抓取。

等抓取结果稳定后，再做：

```text
相机坐标系 -> 机械臂基坐标系
```

---

## 10. 如果你的相机 SDK 直接能输出点云

那你会更简单。

只要把 SDK 输出的点云转换成 PCL 点云：

```cpp
pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGBA>);
```

然后填充：

```cpp
p.x = ...;
p.y = ...;
p.z = ...;
p.r = ...;
p.g = ...;
p.b = ...;
p.a = ...;
```

再传给 GPD 即可。

---

## 11. 如果你的相机 SDK 只给你深度图

那你就需要自己做“深度图 -> 点云”的转换。

### 处理流程

1. 获取深度图 `depth(u, v)`
2. 遍历所有像素
3. 用相机内参计算 X/Y/Z
4. 生成 `pcl::PointCloud<pcl::PointXYZRGBA>`
5. 再接入 GPD

### 伪代码

```cpp
for (int v = 0; v < height; ++v) {
  for (int u = 0; u < width; ++u) {
    float Z = depth(v, u) * depth_scale;
    if (Z <= 0) continue;

    float X = (u - cx) * Z / fx;
    float Y = (v - cy) * Z / fy;

    pcl::PointXYZRGBA p;
    p.x = X;
    p.y = Y;
    p.z = Z;
    p.r = 255;
    p.g = 255;
    p.b = 255;
    cloud->points.push_back(p);
  }
}
```

---

## 12. 先做离线 PCD 输出，调试最方便

强烈建议你先把相机点云保存成 PCD 文件。

### 为什么

因为这样你可以：

- 反复验证同一帧点云
- 方便比较不同参数
- 方便排查是相机问题还是算法问题

### 保存 PCD 的好处

- 不依赖实时相机
- 可以回放
- 可以发给别人帮你分析

---

## 13. 建议你先把点云清洗一下

相机原始点云通常并不适合直接给 GPD。

你最好在进入 GPD 前做一些基础处理：

- 去 NAN
- 限定工作空间
- 体素降采样
- 去离群点
- 去桌面平面（如果需要）

这也是 GPD 为什么要配置 `workspace`、`voxelize`、`remove_outliers` 的原因。

---

## 14. 最适合初学者的调试顺序

### 第一步：只看点云

先确认相机点云在 PCL Viewer 里能正常显示。

### 第二步：保存 PCD

确认你能把同一帧场景保存下来。

### 第三步：用现有 GPD 跑 PCD

确认仓库本身能跑你保存的点云。

### 第四步：把相机程序接进 GPD

让程序不再依赖手工保存 PCD。

### 第五步：再接机械臂

最后再做闭环抓取。

---

## 15. 最容易踩坑的地方

### 坑 1：单位错了

很多深度相机的输出单位是毫米，但 GPD 更适合米制。

### 坑 2：坐标系错了

相机坐标系、机械臂坐标系、世界坐标系要分清。

### 坑 3：点云太脏

桌面噪声、空洞、离群点都会影响抓取结果。

### 坑 4：点云没有颜色字段

仓库里很多地方默认使用 `pcl::PointXYZRGBA`，如果你只传 `XYZ`，可能会碰到字段不匹配的提示。

### 坑 5：实时系统一上来就太复杂

建议先离线，再实时，再闭环，不要一步到位。

---

## 16. 你下一步可以怎么做

你现在最合理的下一步是：

1. 选定你自己的 USB 深度相机型号
2. 确认它的 SDK 输出方式
3. 先导出一帧 PCD
4. 把这帧 PCD 用 `detect_grasps` 跑通
5. 再写一个最小 C++ 程序，把 SDK 输出直接接入 GPD

---

## 17. 如果你要做自己的项目，我建议你最后形成这三个文件

### 文件 1：相机采集程序

负责从 USB 相机取流、生成深度图或点云。

### 文件 2：GPD 检测程序

负责调用 `GraspDetector`，输出抓取位姿。

### 文件 3：机械臂执行程序

负责坐标变换、运动规划和抓取执行。

这三个模块分开，后面最容易维护。

---

## 18. 结论

对你的项目来说，**最重要的不是“直接抓起来”**，而是先把这条链路打通：

> USB 深度相机 → 点云 → GPD → 抓取位姿

只要这条链路稳定了，后面再接树莓派机械臂就会顺很多。

如果你愿意，我下一步可以继续帮你做两件事里的任意一个：

1. 给你写一个“最小 C++ 接入模板”，直接把相机点云接进 GPD
2. 继续帮你做“树莓派机械臂执行位姿转换”的文档
