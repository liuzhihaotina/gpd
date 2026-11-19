# 现有资源下的任意物体精准抓取：最优工程路线

日期：2026-10-27  
状态：`DESIGN_ONLY`；Phase 1 离线基线完成；不授权真机运动。  
前提：用户决定停止标定验证，接受厂家 68 组标定为当前最精确数据。  
目标：不再追求“绝对手眼毫米级证明”，用现有 ArmPi、Aurora930、D435i、GPD、视觉伺服和 IK，把精度做在**相对闭环**里。

## 结论

现有资源下最优路线不是“上 GraspGen/AnyGrasp”，而是：

```text
Aurora 全局 RGB-D + 平面/聚类/OBB
→ 解析 top-down 抓取候选 + GPD 兜底
→ 5-DOF 严格 IK/碰撞/开口过滤
→ 厂家标定只做粗定位到预抓取位
→ 腕部 Aurora 相对视觉伺服（IBVS/IOBVS）精对准
→ D435i 侧视夹爪-物体对齐/开合校验
→ 短距离下降 + 夹爪接触停止
→ 抬升前后侧视确认
```

核心思想：

1. **绝对标定只负责“到附近”**，不负责最后 3–10 mm。
2. **相对视觉伺服负责“对准”**，手眼/FK 的固定误差在图像闭环中抵消。
3. **D435i 不参与绝对 base 变换**，只做图像空间侧视校验；它没有可用的高精度外参，但看夹爪和物体很清楚。
4. **5-DOF 只做 top-down/固定 pitch**，不追任意 6D 姿态。
5. **解析 OBB 为主，GPD 为辅**；GPD 只处理不规则/杂乱，不把稀疏点云失败当模型问题。

## 执行状态（2026-10-27）

- Phase 0 主要污染清理：完成（离线）。旧 `OFFSET` 已删除，`tool_offset` 默认 0；
  `grasp_after_servo.py` 不再默认 30 mm/500；旧平面校正改为显式可选。
  未完成但列为真机前门槛：`T_tool_tcp` 独立配置、Aurora/D435i 帧/话题/时间
  统一、旧成功 pulse 归档。
- Phase 1 OBB 基线：完成（离线）。代码、测试、真实 PCD 结果与 overlay 在
  `agent_context/data/obb_baseline_20261027/`。
- 关键发现：干净深度 PCD 的 OBB 为 28.8 × 26.8 × 28.6 mm，和红块顶面吻合；
  另一个 PCD 只有 166 点、6.3 × 5.3 mm 顶面小片，已标记 `sparse_points_lt_300`
  与 `short_side_lt_8mm`；一个 PCD 完全没有物体深度，正确返回 `NO_OBJECT`。
- 2026-10-27 D435i 斜视修正后复采：深度有效 82.6%，红块 89.2%；红块 OBB
  32.2 × 28.1 × 30.0 mm，6,399 点，无 quality flag；4 帧顶面中心重复范围
  ≤1.3 mm。数据：`agent_context/data/d435i_view_20261027/`。
- 盲选 `best` 会选中约 77 mm 高的机械臂/插排簇；已实现 target seed/ROI：
  投影顶面包含 seed 或 ROI 重叠选簇，超阈值 `TARGET_NOT_FOUND`。
  当前红块 ROI/seed 均选中 cluster 2，6,340 点，32.3 × 28.0 × 29.7 mm。
- 深度恢复不再是全局硬阻塞；Phase 2 用干净 OBB + 显式目标启动。
  稀疏 Aurora 目标仍需按目标重观测/D435i 局部补，不默认全场景多帧。
- Phase 2A 候选生成：完成（离线）。`planning/grasp_candidates.py` 从 base
  OBB 生成长/短轴 yaw × pitch 40/45/50/55 的 top-down 候选，过滤开口、
  桌面间隙、workspace、quality flags；每个候选标记 `ik_status=NOT_EVALUATED`。
  演示：`agent_context/data/grasp_candidates_20261027/`，4 个候选，无运动。
- Phase 2B strict IK：SDK 已在机器人容器内找到并只读验证：
  `/home/ubuntu/ros2_ws/install/kinematics/lib/python3.10/site-packages/kinematics/`
  的 `inverse_kinematics.so`/`forward_kinematics.so`。只用 `get_ik`，不调
  ROS service、不发布 `/servo_controller`。已知 home/x+69 pulse 与历史吻合。
  首次候选探测：中心模式 60 mm 0/4、30 mm 2/4；接入经验 `END_TCP_M` 后
  远点 30 mm 也 0/4，说明远点红块越过实际 TCP 可达范围。近点 demo
  （归档 `trial13_approx_base`）同配置 3/4 通过（pitch 55/50/45），
  证明候选→tool endpoint→SDK IK 链路可用；80 pulse 余量下只剩 pitch 55。
  30/45/60 mm 多档 pregrasp × pitch 40–55：12 候选，3 个通过，全部 pitch 55；
  pitch 50/45/40 抓取余量不足。通用 `T_tool_tcp`、路径碰撞和 ID2 映射仍未完成。
- 回归：395 tests passed；机器人接触仅 SSH/docker 纯 IK 探测，无运动。

## 现有资源

| 资源 | 现状 | 用法 |
|---|---|---|
| ArmPi 5-DOF + 平行夹爪 | ID1 夹爪，ID2 腕转/夹爪旋转；ID3–6 臂；最小有效步约 10 脉冲；无力反馈 | top-down 抓取；ID2 只做 yaw；ID1 位置停止 |
| Aurora930 RGB-D | 640×400，眼在手上，厂家 68 组 hand2cam 已提交 | 全局定位、粗预抓取、腕部 IBVS |
| D435i RGB-D | 848×480，斜视修正后红块 OBB 稳定；侧支架，不随 ID2 转；无可用高精度外参 | **只用图像空间**：局部 OBB/宽度/高度、夹爪-物体平行/居中/开合/持物校验；不参与 base 变换 |
| GPD | CPU C++，已编译；稀疏点云会 0 候选 | 物体分割后的候选生成；不规则/杂乱兜底 |
| 分割/OBB | `segment_object.py`：RANSAC 桌面 + 体素聚类，numpy-only | 扩展为 OBB/顶面/宽度/高度 |
| IK/规划 | `set_pose_target` 只吃 xyz+pitch；严格 pitch、5-DOF | 候选可达性过滤、预抓取/抓取位 |
| 视觉伺服 | `resident_servo_core`：u/v/s 特征，ID3–6 DLS；红色 mask | 泛化为 OBB 特征；ID2 不进腕部伺服 |
| 双相机抓取 | `dual_camera_grasp.py`：Aurora 靠近 + D435i 侧视 + ID2 小步 + 夹爪步进 | 直接复用流程骨架，替换红色检测 |
| 算力 | `/ws` 无 GPU；8 CPU；机械臂端树莓派 | 解析 + GPD + 小模型/线性拟合；不上大网络 |

## 能力边界

可按“任意物体”宣传的范围：

- 不透明、刚性/半刚性、桌面、单目标或轻遮挡；
- 顶面可达，宽度约 10–60 mm，高度约 5–80 mm；
- 重量在舵机/夹爪负载内；
- 夹爪能张开并留 3–5 mm 余量；
- 5-DOF 严格 IK 可达，pitch 在 40–55° 集合内。

不承诺：

- 透明、镜面、纯黑、强反光、软体、易碎、超宽/超高/超重；
- 深筐、强堆叠、完全遮挡、动态物体；
- 任意 6D 姿态、任意方向侧抓；
- 毫米级绝对精度；无力反馈下的“轻夹”。

## 总体状态机

```text
IDLE
→ GLOBAL_SCAN       Aurora RGB-D：桌面、聚类、目标、OBB
→ GRASP_PROPOSAL    解析 top-down + GPD 兜底
→ REACHABILITY      5-DOF IK/碰撞/开口/桌面间隙
→ TRANSFER          预抓取位，高位 6–8 cm
→ WRIST_IBVS        Aurora 特征对齐（u,v,w/s）
→ SIDE_ALIGN        D435i：平行、居中、开口内
→ DESCEND           固定 approach，短距离
→ CLOSE             ID1 步进，位置 plateau 停止
→ LIFT_VERIFY       抬 10–20 mm，D435i before/after
→ PLACE/RELEASE     有支撑后开爪
→ RETREAT/HOME
```

任一阶段失败：`STOP_REVIEW`；不盲目闭爪/回 home/重试。

## 1. 感知：从红色 mask 改为物体几何

### 输入

- Aurora：RGB + depth + camera_info + 同帧 FK/状态。
- D435i：RGB + aligned depth + camera_info；仅图像空间使用。

### 流程

1. RANSAC 桌面平面；记录平面法向/残差。
2. 去桌面、去自点云/夹爪/支架；工作区裁剪。
3. 体素连通聚类；保留所有簇，不默认最大簇就是目标。
4. 目标选择：
   - 单目标：最大/最近/用户点击；
   - 多目标：用户指定或语义提示；
   - 不确定：拒绝或换视角。
5. OBB：
   - 投影到桌面平面，min-area rectangle / PCA；
   - 顶面中心、宽度 `W`、深度 `D`、高度 `H`、yaw `θ`；
   - 记录可见表面/未知区域，不把局部点云当完整物体。
6. 质量门：
   - 点数、深度有效率、高度范围、宽度 < 夹爪开口 − 余量；
   - 不满足 → 换视角/拒绝；不用旧物体尺寸兜底。

### 为什么不用 RGB 颜色做主分割

- 任意物体没有固定颜色；
- 红/橙/黑/透明都会失效；
- RGB 只做实例选择/语义，三维几何仍由深度/OBB 提供。

### 稀疏点云处理

- 先判定是随机掉点还是系统性缺失；当前修正后的 D435i 红块视角深度 89.2%
  有效，不需要默认多帧。
- Aurora 多帧融合仅在目标静止、随机掉点为主时使用；
- 近距离用 D435i 补局部几何/宽度/高度，但**只用于局部，不直接进 base 绝对链**；
- 目标特定失败时换视角/重观测；点云仍不足不强行 GPD，退回解析 OBB 或拒绝。

### 多视角补观测

- 单视角点云不足/目标被夹爪或支架遮挡时，移动腕部到第二观察位（高位，不下降），重新采集；
- 两视角点云变换到同一 base 后融合，保留各自可见表面与未知空间；
- 不把未知区域当空闲空间，不用单帧局部点云补全物体；
- 第二视角失败 → 拒绝或请求人工，不盲目增加姿态。


## 2. 抓取候选：解析为主，GPD 为辅

### 2.1 解析 top-down 候选

对每个 OBB：

```text
grasp_center_xy = OBB center 或向质心/支撑面投影偏移
grasp_z         = table_z + H * grasp_height_ratio
yaw             = OBB 长轴/短轴 ± 90°/180° 对称
width           = 投影夹持宽度 + margin
pitch           = {40, 45, 50, 55}° 中 IK 可达集合
approach        = 由 pitch/yaw 决定的向下向量
```

生成多组：

- 中心抓 / 偏心抓（重心偏移）；
- 长轴抓 / 短轴抓；
- 不同 pitch；
- 不同 ID2 等价角（180° 夹爪对称、方形 90° 对称）。

### 2.2 GPD 兜底

- 只对**目标簇点云**跑 GPD，不对整场景；
- 输出 top-k，过滤：
  - approach 向下/接近 top-down；
  - pitch 在可达集合；
  - 夹爪宽度/开口；
  - 碰撞/桌面间隙；
  - hand 原点 → TCP 的已知工具变换。
- GPD 稀疏失败 → 退回解析；不调参数硬凑。

### 2.3 简单 antipodal 采样（可选）

若 GPD 不可用或不规则物体：

- 估法向；
- 采样相反法向点对；
- 检查宽度、连线接近水平、夹爪体积不碰撞；
- 评分：反平行度、质心投影、间隙、可达性。

### 2.4 5-DOF 可达性过滤

每个候选必须：

```text
strict IK at pregrasp and grasp
pitch within {40..55}°
joint limits + margin
full path collision check
gripper opening <= max_opening - margin
table/object clearance
ID2 within safe range; prefer minimal rotation
```

不通过就换候选，**不放宽 pitch/碰撞去凑**。

## 3. 粗定位：厂家标定只用到预抓取

```text
T_base_grasp = T_base_endpoint(FK) × hand2cam × T_cam_grasp
p_pregrasp   = p_grasp - approach × 0.06..0.08 m
```

- 厂家矩阵的绝对误差由 6–8 cm 的高位余量吸收；
- 到预抓取位后**必须重新观察**，不直接下降；
- 不复用旧成功 pulse、旧 OFFSET、旧平面校正；
- FK 只作为模型输入，不当硬件实测。

### 必须清理的旧补偿

当前代码仍有旧链补偿，和厂家矩阵冲突：

1. `gpd_pose_to_arm.py`：

```python
OFFSET = np.array([+0.0100, +0.0090, -0.0690])
pos = pos + OFFSET
```

这会把抓取点整体下移 69 mm，是旧 3 点标定的单位置补偿。  
厂家矩阵启用后应删除或改为 `OFFSET=0`；工具几何另建 `T_tool_tcp`，不要混在 hand-eye 里。  
仓库有两份副本（`/ws/aurora930_ros2_pcd_bridge/`、`/ws/deptrum_ws/src/aurora930_ros2_pcd_bridge/`），要同步处理。

2. `perception_plane_correction_v1.json`：

```text
scale ≈ 1.0896
translation ≈ [-59.6, +24.3] mm
```

旧链拟合，必须停用；`run_online_perception_plan_readonly.py` 默认还会加载，需显式绕过或改为不使用。

3. `grasp_after_servo.py`：

```text
--grip 500 / --descend 30 / px_per_mm 3.5
```

固定值只对历史木块；任意物体需按 OBB 宽度/高度/夹爪开度生成。

## 4. 精对准：相对视觉伺服

### 4.1 腕部 Aurora IBVS

特征：

```text
f = [u, v, s]   或   [u, v, w, Z]
u,v = 目标质心/顶面中心
s   = sqrt(area) 或 bbox width
Z   = 深度
```

目标：

```text
u* = 图像中心 + 工具偏移
v* = 图像中心 + 工具偏移
w* = fx × W_object / Z_grasp
```

其中 `W_object` 来自 OBB，`Z_grasp` 是期望抓取距离。  
工具偏移只需一次示教/标定，与手眼绝对矩阵解耦。

控制：

```text
e  = f - f*
dq = -λ J⁺ e
```

- `J` 用现有 `visual_servo_axis_map` 作初值；
- 在线 Broyden 更新，适应姿态/载荷；
- 轴限 ID3–6；**ID2 不进腕部伺服**；
- 每步限幅、总预算、发散/丢目标停止；
- 连续两周期进入死区才允许下一步。

### 4.2 D435i 侧视

D435i 不参与 base 变换，只做：

- 夹爪两指与物体边缘的平行误差；
- 物体是否在两指开口内；
- 左右间隙是否均衡；
- 闭合前物体是否被夹爪挡住/推出；
- 抬升前后物体是否随夹爪移动。

控制：

- 平行误差 → ID2 小步（例如 ±5 脉冲，最多 3–4 步）；
- 居中/间隙 → 微调 ID6/ID3 或短距离横移；
- 不收敛 → 停止，不闭爪。

### 4.3 目标特征不必逐物体示教

一次成功抓取示教得到：

```text
u*, v*, w*/Z* 关系, 工具偏移, D435i 平行/间隙阈值
```

之后按物体宽度 `W_object` 和抓取深度 `Z_grasp` 参数化：

```text
w* = fx * W_object / Z_grasp
```

不同物体只改目标宽度/深度，不重教整套轨迹。

### 4.4 微动精度

标定库最小有效步约 10 脉冲，单轴约 4–6 mm。  
可用**多轴协同微动**突破单轴量化：

- 用雅可比求小幅 Cartesian 修正；
- 让 ID3/ID4/ID5 同时反向小步，抵消大部分运动，只留小净位移；
- 仍受死区/回差限制，需要实测；只作为末端精修，不替代 IBVS。

这不改变“无力反馈”的事实；最终夹持靠机械自定心/柔性指面吸收。

## 5. 下降、闭合、抬升

### 下降

- 从预抓取位沿 approach 方向短距离下降；
- 用严格 IK，不用舵机盲推；
- 最后 10–20 mm 若腕部相机被夹爪/物体遮挡，用 D435i 监看或开环到示教抓取位；
- 深度/图像异常立即停。

### 闭合

- ID1 步进（例如每次 +30 脉冲）；
- 读硬件位置；
- 位置 plateau / 不再增加 → 接触/堵转，停止；
- 目标宽度由 OBB 宽度 + margin 给出，不固定 500/550；
- 不宣称“力控制”；只是位置停止。

### 抬升验证

- 抬 10–20 mm；
- D435i before/after：物体是否随夹爪移动、是否滑落/倾斜；
- 通过才搬运；失败回 `STOP_REVIEW`，不自动重试。

## 6. 为什么这是现有资源下的最优

| 方案 | 绝对标定依赖 | 任意物体 | CPU 可行 | 5-DOF 适配 | 结论 |
|---|---|---|---|---|---|
| 厂家矩阵 + GPD + 直接 IK | 高 | 中 | 是 | 中 | 绝对误差直接进抓取，放大了 18.9 mm 警告 |
| GraspGen/AnyGrasp | 中 | 高 | 否（需 GPU） | 差（6-DoF 候选多不可达） | 现有资源不满足；后期可选 |
| 纯 RGB 红块伺服 | 低 | 否 | 是 | 好 | 只适合红色木块 |
| **OBB + top-down + IBVS + D435i 侧视** | **低（只用粗定位）** | **中高（包络内）** | **是** | **好** | **推荐** |
| VLA/端到端 | 低 | 高 | 否 | 差 | 非毫米级，数据/算力不足 |

关键收益：

- 手眼/FK 的固定偏差在 IBVS 中抵消；
- D435i 不需要外参；
- 解析 OBB 对任意不透明刚性物体成立；
- GPD 只在需要时兜底；
- 不依赖 GPU/大模型；
- 每一步都有可观测失败条件。

## 7. 实施顺序

### Phase 0：清理旧链（离线，无运动）

1. 删除/置零 `gpd_pose_to_arm.py` 的旧 `OFFSET`；两份副本同步。
2. 停用 `perception_plane_correction_v1.json` 默认加载。
3. 把 `T_tool_tcp` 独立成配置，不塞进 hand-eye。
4. 统一 Aurora/D435i 的 frame、topic、时间戳、单位。
5. 归档旧成功 pulse，不再作为默认值。

### Phase 1：物体几何离线基线（无运动）

1. 用归档 PCD/RGB-D 跑平面/聚类/OBB。
2. 输出：中心、宽/深/高、yaw、点云质量。
3. 对红块、橘子、不同颜色/形状物体离线重放。
4. 目标：OBB 中心/宽度重复性可量化；不达标先修深度/分割。
5. D435i 修正视角已完成红块 4 帧重复性基线：顶面中心 std ≤0.45 mm，
   范围 ≤1.3 mm；宽/高 std <1 mm。仅 camera frame，不做 base 变换。

### Phase 2：候选 + IK 离线过滤（无运动）

**2A 候选生成（已完成）**

1. 目标选择：已实现 seed/ROI 投影选簇；禁止全局 best 直接授权。
2. 解析 top-down 候选：长/短轴 yaw × pitch {40,45,50,55}；只用
   `quality_flags=[]` 的 OBB 进候选。
3. 几何门：夹爪开口 + margin、桌面间隙、可选 workspace、OBB quality。
4. 输出 `grasp_center` / `pregrasp_center` / width / opening / yaw / pitch；
   每个候选 `ik_status=NOT_EVALUATED`。
5. 统计几何接受率和拒绝原因；演示数据
   `agent_context/data/grasp_candidates_20261027/`。

**2B strict IK（SDK 已找到，待完整化）**

1. 机器人容器内 `kinematics` 包已可纯 Python `get_ik` 调用；无需 service。
2. 已加经验 `END_TCP_M` endpoint 变换：红块远点 `r≈0.326 m` 全拒；
   近点 demo 3/4，80-pulse 关节余量下仅 pitch 55 通过。
3. 通用 `T_tool_tcp`（不是只对红块的经验向量）、ID2 映射、关节限位、
   路径碰撞仍未完成。
4. 统计可达率、被拒原因；不通过不放宽 pitch/碰撞去凑。
5. 目标：包络内物体至少有一个高 margin 候选；离线审阅后才申请运动授权。

### Phase 3：预抓取 + 腕部 IBVS（监督，低速）

1. 厂家矩阵粗定位到预抓取位。
2. 用 OBB 特征跑 IBVS，不闭爪。
3. 记录收敛误差、步数、Jacobian/Broyden 更新。
4. 目标：连续两周期进入死区；失败可解释。

### Phase 4：D435i 侧视 + 闭合 + 抬升（监督）

1. 平行/居中/开口内检查。
2. ID1 步进闭合，位置 plateau 停止。
3. 抬 10–20 mm，D435i before/after。
4. 目标：物体随夹爪离桌，无滑落/推出。

### Phase 5：任意物体包络测试

- 每类 5 位置 × 3 次 = 15 次；
- 记录成功率、拒绝率、失败类型、碰撞、滑落；
- 包络外拒绝，不硬抓。

### Phase 6：数据飞轮 / 可选学习

- 记录每次 OBB、候选、特征、伺服轨迹、闭合、侧视结果；
- 调解析评分/Jacobian/阈值；
- 数据足够后，再考虑小型 2.5D 抓取网络或成功分类器；
- 仍不优先上 6-DoF/VLA。

## 7.1 当前下一步（2026-10-27）

1. 冻结当前 D435i 视角为离线 fixture；只用它做局部 OBB/宽度/高度和后续
   侧视校验，不做 base 变换。
2. Phase 2A 已完成：base OBB → top-down 候选 → 开口/桌面/workspace 几何门。
3. Phase 2B：SDK IK 已找到；经验 TCP 向量已让红块远点全部被拒；30/45/60 mm
   多档 pregrasp 已跑通，near pitch55 3 个通过。下一步接通用 `T_tool_tcp`、
   ID2 映射、关节限位和路径碰撞；候选当前仍不能当作可执行计划。
4. 深度恢复降级为目标特定步骤：只有稀疏 Aurora/新物体失败时才做多帧或
   换视角，不默认全场景多帧。
5. 离线候选审阅通过后，再单独申请监督预抓取；当前不动臂、不闭爪。

## 8. 关键风险

1. **深度稀疏/缺失**：按目标判定；当前 D435i 红块视角充足，Aurora 稀疏目标才做多帧/换视角/D435i 局部补；D435i 不外参。
2. **5-DOF 可达性**：候选多但 IK 不可达；必须离线统计可达率。
3. **夹爪无力反馈**：位置 plateau 不是力；易碎物不自动。
4. **ID2 不随相机转**：腕部图像不能直接测夹爪 yaw；必须 D435i 侧视或开环映射。
5. **回差/方向相关迟滞**：IBVS 闭环可吸收一部分；D435i 复核；不写固定补偿。
6. **旧 OFFSET/平面校正污染**：必须先清理，否则厂家矩阵被旧补偿抵消。
7. **单姿态/单物体过拟合**：每类 15 次、多位置；不把一次成功当通用。
8. **strict IK 完整性**：SDK 包已找到，但候选中心直连 IK、未接
   `T_tool_tcp`/ID2/碰撞；不得把首次 2/4 探测标为可执行计划。
9. **盲选/混帧**：全局 `best` 会选机械臂/插排；D435i PointCloud2 在
   `camera_depth_optical_frame`，RGB-D 重建在 `camera_color_optical_frame`，
   不混用、不直接拿 topic 盲跑 OBB。

## 9. 验收目标

包络内：

- 抓取成功率目标 ≥80–90%（工程目标，不是保证）；
- 预抓取/接触位置误差目标 3–5 mm；
- 抬升验证成功率 ≥90%；
- 包络外拒绝率 100%（明确拒绝，不硬抓）；
- 零撞桌、零高空释放、零未授权闭合。

## 10. 相关文件

- `tools/arm_visual_servo_external/src/human_direct/dual_camera_grasp.py`
- `tools/arm_visual_servo_external/src/human_direct/resident_servo_core.py`
- `tools/arm_visual_servo_external/src/human_direct/visual_servo_approach.py`
- `tools/arm_visual_servo_external/src/human_direct/grasp_after_servo.py`
- `/ws/aurora930_ros2_pcd_bridge/segment_object.py`
- `/ws/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py`
- `/ws/aurora930_ros2_pcd_bridge/run_grasp.sh`
- `/ws/docs/真机/跨物体自主抓取完整规划.md`
- `/ws/docs/真机/tmp/plan/现有资料抓取能力边界与可交付精度_20261022.md`

## 证据边界

- 本文是设计，不是真机结果。
- 厂家标定已接受为最佳可用输入；C1 的 18.9 mm / 4.8° 输入自洽性警告仍保留，不能宣称绝对毫米精度。
- 任何运动/下降/闭爪仍需单独授权。
