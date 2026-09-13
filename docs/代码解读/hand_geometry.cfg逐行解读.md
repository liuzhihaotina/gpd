# `hand_geometry.cfg` 逐行解读

- 配置文件：[cfg/hand_geometry.cfg](../../cfg/hand_geometry.cfg)
- 参数类：[include/gpd/candidate/hand_geometry.h](../../include/gpd/candidate/hand_geometry.h)
- 读取实现：[src/gpd/candidate/hand_geometry.cpp](../../src/gpd/candidate/hand_geometry.cpp)
- 配置解析器：[config_file.h 逐行解读](./config_file.h逐行解读.md)、[config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)
- 主配置：[eigen_params.cfg 逐行解读](./eigen_params.cfg逐行解读.md)

> 行号按当前 `cfg/hand_geometry.cfg` 记录。配置调整后，优先按配置键定位。

## 1. 文件用途

`hand_geometry.cfg` 描述 GPD 搜索候选时使用的两指夹爪几何。当前文件只有 12 行、5 个有效配置键：

```text
finger_width
hand_outer_diameter
hand_depth
hand_height
init_bite
```

这些参数不是只用于绘图。它们会影响：

```text
手指离散放置范围
  -> 手指与点云碰撞检查
  -> 夹爪闭合区域
  -> 候选抓取深度
  -> 点云局部裁剪高度
  -> 候选搜索邻域半径
  -> 完整夹爪工作空间过滤
  -> 夹爪可视化尺寸
```

因此，夹爪参数与真实硬件不一致时，算法可能输出几何上不适合真实夹爪的抓取。

## 2. 文件如何被加载

`cfg/eigen_params.cfg` 通过以下配置指向本文件：

```cfg
hand_geometry_filename = ../cfg/hand_geometry.cfg
```

`GraspDetector` 读取路径并构造 `HandGeometry`：

```cpp
std::string hand_geometry_filename =
    config_file.getValueOfKeyAsString("hand_geometry_filename", "");
if (hand_geometry_filename == "0") {
  hand_geometry_filename = config_filename;
}
candidate::HandGeometry hand_geom(hand_geometry_filename);
std::cout << hand_geom;
```

调用链：

```text
eigen_params.cfg
  -> hand_geometry_filename
  -> GraspDetector::GraspDetector()
  -> HandGeometry(filepath)
  -> ConfigFile::ExtractKeys()
  -> 读取 5 个 double
  -> 复制到 HandSearch::Parameters
  -> 候选生成和过滤
```

相关源码：

- `src/gpd/grasp_detector.cpp` 第 12～19 行
- `src/gpd/candidate/hand_geometry.cpp` 第 22～31 行

路径规则：`../cfg/hand_geometry.cfg` 相对于**程序当前工作目录**解析，不是相对于 `eigen_params.cfg` 文件自身解析。仓库常见用法是从 `build/` 运行。

若 `hand_geometry_filename = 0`，`GraspDetector` 会改为从主配置文件读取这 5 个键，适合把所有参数写进同一个 `.cfg`。

## 3. 坐标方向和尺寸关系

夹爪尺寸方向示意：

![夹爪几何参数与方向示意图](../assets/gripper_geometry_parameters_gpt-image-2.png)

GPD 中单个抓取使用三个互相正交的局部方向：

- `approach`：夹爪接近物体、手指向前伸入的方向。
- `binormal`：两根手指开合方向。
- `axis`：夹爪上下高度方向。

参数与方向对应：

| 参数 | 方向 | 几何含义 |
|---|---|---|
| `finger_width` | `binormal` | 单根手指沿开合方向的厚度 |
| `hand_outer_diameter` | `binormal` | 两根手指外缘之间总宽度 |
| `hand_depth` | `approach` | 手指从根部到指尖的长度 |
| `hand_height` | `axis` | 中心到单侧边界的距离，即半高度 |
| `init_bite` | `approach` | 初始候选至少伸入/覆盖物体的深度 |

关键公式：

```text
理论最大内开口
  = hand_outer_diameter - 2 × finger_width
  = 0.12 - 2 × 0.01
  = 0.10 m
```

```text
夹爪完整高度
  = 2 × hand_height
  = 2 × 0.02
  = 0.04 m
```

这里的理论最大内开口是几何推导。主配置还可通过 `max_aperture` 设置更严格的软件过滤上限；当前 `eigen_params.cfg` 使用 `0.085 m`，小于理论 0.10 m。

## 4. 第 1～2 行：标题注释

### 4.1 第 1 行

```cfg
# ==== Robot Hand Geometry Parameters ====
```

注释标题，表示本文件保存机器人夹爪几何参数。

配置解析器在第一个 `#` 处删除后续文本，因此该行不会进入键值表。

### 4.2 第 2 行

```cfg
# ========================================
```

视觉分隔线，无运行时作用。

## 5. 第 3～7 行：参数说明注释

### 5.1 第 3 行：`finger_width` 说明

```cfg
#   finger_width: the width of the finger
```

说明 `finger_width` 表示单根夹爪手指宽度。

更精确地说，在 `FingerHand` 的碰撞检测中，它是单根手指沿 `binormal` 开合方向占用的宽度。

### 5.2 第 4 行：`outer_diameter` 说明

```cfg
#   outer_diameter: the diameter of the robot hand (= maximum aperture + 2 * finger width)
```

说明夹爪外宽关系：

```text
外宽 = 最大内开口 + 2 × 单指宽度
```

注意注释名写 `outer_diameter`，实际有效配置键是：

```cfg
hand_outer_diameter
```

如果写成 `outer_diameter = 0.12`，`HandGeometry` 不会读取它，而会对 `hand_outer_diameter` 使用源码默认值 `0.12`。

### 5.3 第 5 行：`hand_depth` 说明

```cfg
#   hand_depth: the finger length (measured from hand base to finger tip)
```

表示手指沿 `approach` 方向从夹爪根部到指尖的长度。

该参数同时决定：

- 候选夹爪能覆盖的最大深度。
- 手指碰撞检测前后边界。
- `deepen_hand` 最深推进距离。
- 搜索和绘图中的夹爪纵向尺寸。

### 5.4 第 6 行：`hand_height` 说明

```cfg
#   hand_height: the height of the hand
```

该注释较简略。根据 `hand_geometry.h` 和实际使用代码，`hand_height` 是夹爪中心沿 `axis` 到单侧边界的距离，即**半高度**。

`PointList::cropByHandHeight(hand_geometry_.height_)` 使用对称高度范围；绘图代码使用 `2.0 * hand_geom.height_` 作为完整尺寸。

因此当前 `0.02 m` 表示完整高度 `0.04 m`，不是完整高度 0.02 m。

### 5.5 第 7 行：`init_bite` 说明

```cfg
#   init_bite: the minimum amount of the object to be covered by the hand
```

表示初始候选至少让夹爪沿 `approach` 方向覆盖或咬入物体的深度。

它不是物理手指尺寸，也不是夹爪开口。候选评估先以该深度检查手指位置；若 `deepen_hand = 1`，再以 5 mm 步长尝试推进，最大不超过 `hand_depth`。

## 6. 第 8 行：单根手指宽度

```cfg
finger_width = 0.01
```

当前值：

```text
0.01 m = 1 cm = 10 mm
```

### 读取位置

```cpp
finger_width_ = config_file.getValueOfKey<double>("finger_width", 0.01);
```

对应源码：`src/gpd/candidate/hand_geometry.cpp` 第 25 行。

若该键缺失，默认值也是 `0.01`。

### 保存位置

读取后存入：

```cpp
HandGeometry::finger_width_
```

声明：`include/gpd/candidate/hand_geometry.h` 第 74 行。

### 实际用途

#### 1. 生成手指离散位置

`FingerHand` 构造函数使用：

```cpp
fs_half.setLinSpaced(num_placements, 0.0,
                     hand_outer_diameter - finger_width);
```

手指宽度参与可选手指位置范围计算。

#### 2. 手指碰撞检查

```cpp
if (x > finger_spacing_(idx) &&
    x < finger_spacing_(idx) + finger_width_) {
  return false;
}
```

若点落入某根手指占据区，该手指位置发生碰撞。

#### 3. 推导夹爪内开口

两根手指各占一个 `finger_width`：

```text
inner aperture ≈ outer diameter - 2 × finger width
```

#### 4. 候选搜索邻域

`HandSearch` 计算内部搜索半径时使用：

```cpp
hand_geom.outer_diameter_ - hand_geom.finger_width_
```

#### 5. 绘图

绘图器按该宽度画两根手指。

### 调参影响

- 配得太小：算法低估手指实体占用，可能接受真实手指会碰撞的抓取。
- 配得太大：算法过度判断碰撞，减少可行候选。
- 应测量实际会进入点云区域的手指厚度，包括保护套或软指垫。

## 7. 第 9 行：夹爪外宽

```cfg
hand_outer_diameter = 0.12
```

当前值：

```text
0.12 m = 12 cm = 120 mm
```

表示沿 `binormal` 方向，两根手指最外侧边缘之间的总宽度。

### 读取位置

```cpp
outer_diameter_ =
    config_file.getValueOfKey<double>("hand_outer_diameter", 0.12);
```

对应源码：`src/gpd/candidate/hand_geometry.cpp` 第 26～27 行。

若该键缺失，默认值为 `0.12`。

### 保存位置

```cpp
HandGeometry::outer_diameter_
```

成员名省略了配置键中的 `hand_` 前缀。

### 实际用途

#### 1. 手指放置搜索范围

`FingerHand` 在外宽范围内离散生成左右手指位置。

#### 2. 候选邻域半径

`HandSearch` 构造时计算：

```cpp
hand_dims << hand_geom.outer_diameter_ - hand_geom.finger_width_,
    hand_geom.depth_, hand_geom.height_ / 2.0;
nn_radius_ = hand_dims.maxCoeff();
```

当前几何下：

```text
outer_diameter - finger_width = 0.11 m
hand_depth                   = 0.06 m
hand_height / 2              = 0.01 m
```

所以这一步的候选评估邻域半径取最大值 `0.11 m`。

该内部 `nn_radius_` 与主配置中的 `nn_radius = 0.01` 不同：主配置值用于估计局部参考系，本处半径用于收集可覆盖完整夹爪的邻域点。

#### 3. 工作空间过滤

`GraspDetector::filterGraspsWorkspace()` 使用：

```cpp
double half_width = 0.5 * hand_geometry.outer_diameter_;
```

从抓取中心沿 `binormal` 正负方向各移动 0.06 m，估计夹爪左右外边界。

#### 4. 绘图

决定夹爪两侧外缘距离和底座宽度。

### 与真实开口关系

当前理论内开口约为 0.10 m，但 `eigen_params.cfg` 的：

```cfg
max_aperture = 0.085
```

把最终接受的抓取宽度收紧到 8.5 cm。

### 调参影响

- 配得太大：算法可能搜索超出真实夹爪结构的手指位置，并扩大碰撞/工作空间范围。
- 配得太小：真实可用开口未被充分利用，宽物体候选减少。
- 不要直接把电机标称行程填成外宽；应使用“最大内开口 + 两侧手指实体宽度”。

## 8. 第 10 行：手指深度

```cfg
hand_depth = 0.06
```

当前值：

```text
0.06 m = 6 cm = 60 mm
```

表示手指沿 `approach` 方向从夹爪根部到指尖的长度。

### 读取位置

```cpp
depth_ = config_file.getValueOfKey<double>("hand_depth", 0.06);
```

对应源码：`src/gpd/candidate/hand_geometry.cpp` 第 28 行。

若键缺失，默认值为 `0.06`。

### 保存位置

```cpp
HandGeometry::depth_
```

### 实际用途

#### 1. 定义手指前后边界

`FingerHand::evaluateFingers()` 中：

```cpp
top_ = bite;
bottom_ = bite - hand_depth_;
```

`top_` 表示指尖侧边界，`bottom_` 表示夹爪根部边界。

#### 2. 防止夹爪背部碰撞

如果点位于 `bottom_` 更后方，当前手指推进位置会被判定不可行。

#### 3. 限制最大推进

`HandSet` 开启 `deepen_hand` 后调用：

```cpp
finger_hand.deepenHand(points, init_bite_, depth_);
```

最大推进深度为 `hand_depth`。

#### 4. 候选搜索邻域

参与 `HandSearch::nn_radius_` 的最大尺寸计算。

#### 5. 工作空间过滤和绘图

过滤器沿 `approach` 推进 `depth_` 构造夹爪顶部点；绘图器按该尺寸绘制手指。

### 调参影响

- 配得太长：算法可能认为夹爪能深入真实硬件够不到的位置，也会扩大工作空间边界。
- 配得太短：深抓取被拒绝，候选包覆深度降低。
- 应测量有效手指长度；若底座前部会提前碰撞，不能只量细长指尖部分。

## 9. 第 11 行：夹爪半高度

```cfg
hand_height = 0.02
```

当前值：

```text
半高度 = 0.02 m = 20 mm
完整高度 = 0.04 m = 40 mm
```

### 读取位置

```cpp
height_ = config_file.getValueOfKey<double>("hand_height", 0.02);
```

对应源码：`src/gpd/candidate/hand_geometry.cpp` 第 29 行。

若键缺失，默认值为 `0.02`。

### 保存位置

```cpp
HandGeometry::height_
```

头文件注释明确说明：

```text
the hand extends plus/minus this along the hand axis
```

即夹爪沿 `axis` 方向扩展 `±height_`。

### 实际用途

#### 1. 按夹爪高度裁剪局部点云

```cpp
point_list_frame.cropByHandHeight(hand_geometry_.height_);
```

只让位于夹爪上下高度范围内的点参与手指碰撞和闭合区域判断。

#### 2. 候选搜索邻域尺寸

`HandSearch` 的内部半径计算使用 `height_ / 2.0`。这与其他位置把 `height_` 当半高度的方式不完全直观，但这是当前源码行为。

#### 3. 绘图

`plot.cpp` 多处使用：

```cpp
2.0 * hand_geom.height_
```

作为夹爪完整高度。

### 调参影响

- 配得太小：上下方向的点可能被裁掉，算法低估碰撞或缺少对握证据。
- 配得太大：混入夹爪实际高度之外的点，可能误判碰撞或物体支撑。
- 应测量会参与抓取和碰撞的手指实体完整高度，再除以 2 填入。

## 10. 第 12 行：初始咬入深度

```cfg
init_bite = 0.01
```

当前值：

```text
0.01 m = 1 cm = 10 mm
```

它表示首次评估候选时，手指沿 `approach` 方向覆盖物体的最小深度。

### 读取位置

```cpp
init_bite_ = config_file.getValueOfKey<double>("init_bite", 0.01);
```

对应源码：`src/gpd/candidate/hand_geometry.cpp` 第 30 行。

若键缺失，默认值为 `0.01`。

### 保存位置

```cpp
HandGeometry::init_bite_
```

### 实际用途

`HandSet::evalHands()` 首次调用：

```cpp
finger_hand.evaluateFingers(point_list_cropped.getPoints(),
                            hand_geometry_.init_bite_);
```

`FingerHand` 随后设置：

```cpp
top_ = bite;
bottom_ = bite - hand_depth_;
```

若存在可行手指位置且 `deepen_hand = 1`，继续调用：

```cpp
finger_hand.deepenHand(point_list_cropped.getPoints(),
                       hand_geometry_.init_bite_,
                       hand_geometry_.depth_);
```

`deepenHand()` 从 `init_bite + 0.005 m` 开始，以 5 mm 步长尝试增加咬入深度，直到碰撞或达到 `hand_depth`。

### 调参影响

- 配得太小：浅表接触也可能成为候选，抓取包覆不足。
- 配得太大：要求初始深抓，狭窄空间或浅物体候选减少。
- 必须满足合理关系：`0 <= init_bite <= hand_depth`。
- 当前源码不检查该关系，配置者需要自己保证。

## 11. 文件结尾

当前文件共有 12 行，最后一行是 `init_bite`。末尾换行不产生额外配置项。

## 12. 五个键与 C++ 成员映射

| 配置键 | 当前值 | 缺失时默认值 | `HandGeometry` 成员 | 主要使用者 |
|---|---:|---:|---|---|
| `finger_width` | `0.01` | `0.01` | `finger_width_` | `FingerHand` 碰撞、手指位置、绘图 |
| `hand_outer_diameter` | `0.12` | `0.12` | `outer_diameter_` | `FingerHand`、`HandSearch`、工作空间过滤、绘图 |
| `hand_depth` | `0.06` | `0.06` | `depth_` | `FingerHand`、推进、过滤、绘图 |
| `hand_height` | `0.02` | `0.02` | `height_` | 点云高度裁剪、邻域尺寸、绘图 |
| `init_bite` | `0.01` | `0.01` | `init_bite_` | 初始手指评估、`deepenHand` |

本文件当前值与 `HandGeometry(filepath)` 的源码默认值完全相同。因此删除某个键时，当前版本仍可能表现相同；保留显式值更利于记录真实夹爪尺寸和后续调参。

## 13. 参数合法性关系

当前 `HandGeometry` 构造函数只读取数值，不验证范围。配置应自行满足：

```text
finger_width > 0
hand_outer_diameter > 2 × finger_width
hand_depth > 0
hand_height > 0
0 <= init_bite <= hand_depth
```

还应与主配置保持一致：

```text
min_aperture >= 0
max_aperture <= hand_outer_diameter - 2 × finger_width
min_aperture <= max_aperture
```

当前文件和 `eigen_params.cfg`：

```text
理论最大内开口 = 0.10 m
max_aperture    = 0.085 m
```

关系合理，软件过滤上限比理论机械内开口小 15 mm。

## 14. 参数错误的典型后果

| 错误 | 可能结果 |
|---|---|
| 点云用毫米，参数用米 | 夹爪相对点云缩小 1000 倍，几乎无有效候选 |
| `finger_width` 太小 | 漏判真实手指碰撞 |
| `finger_width` 太大 | 可行手指位置被过度过滤 |
| `hand_outer_diameter` 太大 | 输出真实夹爪张不开的候选 |
| `hand_outer_diameter` 太小 | 宽物体候选丢失 |
| `hand_depth` 太大 | 输出真实手指够不到或底座碰撞的深抓取 |
| `hand_depth` 太小 | 抓取过浅、候选减少 |
| 把完整高度直接填入 `hand_height` | 算法使用的完整高度变成真实值两倍 |
| `init_bite > hand_depth` | 推进范围不合理，候选评估行为失真 |
| 负数或零尺寸 | 下游几何计算异常；源码不会主动拒绝 |

## 15. 实际测量建议

录入真实夹爪前，统一使用米：

1. 测单根手指沿开合方向的实体厚度，填 `finger_width`。
2. 夹爪张到计划使用的最大位置，测两指外缘总宽，填 `hand_outer_diameter`。
3. 测手指从可能碰撞的根部前缘到指尖长度，填 `hand_depth`。
4. 测手指/夹爪碰撞体完整高度，除以 2 后填 `hand_height`。
5. 根据稳定抓取所需最小包覆深度设置 `init_bite`。
6. 回到主配置校验 `min_aperture`、`max_aperture`。
7. 用 `plot_candidates` 或 `plot_selected_grasps` 检查可视化夹爪是否与点云比例一致。

软指垫、保护壳、螺钉突出、夹爪底座等真实碰撞体，如果会进入目标附近，也应体现在保守几何尺寸中。

## 16. 当前配置整体含义

```text
两指夹爪
  单指厚度：10 mm
  两指外缘总宽：120 mm
  理论最大内开口：100 mm
  手指长度：60 mm
  完整高度：40 mm
  初始咬入深度：10 mm
```

主配置再把可接受抓取宽度限制为 `0～85 mm`。算法使用这些尺寸生成候选、检查局部碰撞、裁剪点云、过滤工作空间并绘制夹爪。

本文解释当前配置和源码行为，不修改任何几何参数。
