# 稀疏点云抓取问题与解决方案

> 2026-10-27 更新：完整联网调研见
> [`precision_grasping_research_20261027.md`](precision_grasping_research_20261027.md)；
> 厂家标定验证见
> [`calibration_validation_plan_20261027.md`](calibration_validation_plan_20261027.md)。
> 本文保留为 2026-10-26 的稀疏点云问题记录，不再作为方案总表。

**问题时间：** 2026-10-26  
**问题描述：** GPD 在 Aurora 930 点云上生成 0 个抓取候选  
**根本原因：** 远距离点云稀疏（97 点，2.6×2.2×1.0 cm 物体），GPD 无法找到合适的抓取点

---

## 当前问题诊断

**场景：**
- 物体：红色木块（小尺寸）
- Aurora 930：机械臂上固定相机，距离桌面约 20-30cm
- 点云：8668 点总量，物体区域仅 97 点
- 桌面倾斜：26.5°

**GPD 失败：**
```
Generated 93 hand sets.
Number of grasp candidates within workspace and gripper width: 0
```
- 生成了候选，但全部被过滤掉
- 可能原因：物体太小、点云密度不足、夹爪宽度不匹配

---

## 解决方案（按优先级）

### 1. GPD 粗定位 + D435i 精细规划（推荐，本周实现）

**原理：** 两阶段抓取，利用各相机优势

**流程：**
1. **粗定位（Aurora 930 + GPD）：**
   - 从远处检测物体大致位置
   - IK 移动到预抓取位（木块上方 3-5cm）

2. **精细规划（D435i 腕部相机）：**
   - 近距离（3-5cm）采集高密度点云和清晰 RGB
   - 方法选择：
     - **几何方法**（最快）：RGB 轮廓检测 → 质心和主轴（PCA）→ 对齐夹爪
     - **学习方法**（更通用）：GG-CNN / Contact-GraspNet

3. **执行：**
   - 视觉伺服精修对准
   - 沿主轴下降 + 闭爪

**优点：**
- 利用近距离高精度
- 不依赖远距离稀疏点云
- RGB 纹理信息比纯几何更鲁棒
- 已有视觉伺服框架可复用

**状态：**
- 第 1 步（粗定位）：已实现（`real_grasp.sh --stop-at-pregrasp`）
- 第 2 步（D435i 规划）：待实现
- 第 3 步（伺服执行）：已实现（`resident_servo_node.py`）

**下一步：**
- 在预抓取位用 D435i 采集 RGB-D
- 实现简单几何抓取规划（质心 + 主轴）
- 集成到 `10_gpd_servo_grasp.sh`

---

### 2. 放宽 GPD 参数（临时措施）

**方法：**
```bash
bash run_grasp.sh --pcd <file> --relaxed --auto-workspace
```

**参数调整：**
- `--relaxed`: obj-min-height=5mm（默认 8mm），max=120mm（默认 80mm）
- `--auto-workspace`: 自动尝试多组 workspace

**适用场景：** 物体稍大或点云稍密集时可能有效

**限制：** 对于 97 点的极稀疏情况仍可能失败

---

### 3. 基于学习的抓取方法（长期方向）

**开源项目：**

#### Contact-GraspNet（NVIDIA, 2021）
- **输入：** RGB-D
- **输出：** 6-DOF 接触式抓取位姿
- **优点：** 对稀疏点云和未知物体更鲁棒
- **仓库：** `NVlabs/contact_graspnet`
- **适用：** 替代 GPD，处理复杂场景

#### GG-CNN（Closing the Loop, RSS 2018）
- **输入：** 深度图
- **输出：** 逐像素抓取质量、角度、宽度
- **优点：** 实时闭环，适合平面抓取
- **仓库：** `dougsm/ggcnn`
- **适用：** 桌面抓取，可视觉伺服闭环

#### AnyGrasp（GraspNet SDK）
- **类型：** GPD 升级版
- **优点：** 对稀疏点云更鲁棒，通用性强
- **仓库：** `graspnet/anygrasp_sdk`
- **限制：** 部分功能需商业授权

#### ViSP（视觉伺服库）
- **功能：** 成熟的 IBVS/PBVS/2.5D 视觉伺服
- **包含：** ArUco/AprilTag 位姿估计
- **仓库：** `lagadic/visp`
- **适用：** 如果物体可以贴标记，直接用位姿估计

---

### 4. 简单几何方法（今天可实现）

**适用场景：** 已知物体形状（立方体、圆柱）

**方法：**
1. D435i 在预抓取位采集 RGB
2. 检测物体轮廓（OpenCV `findContours`）
3. 计算质心和主轴（`cv2.moments` + PCA）
4. 对齐夹爪到主轴，下降抓取

**优点：**
- 实现简单，无需训练
- 延迟低（<100ms）
- 适合规则物体

**限制：**
- 通用性差，每种物体需调参
- 复杂形状失效

---

## 相关文献与项目

**论文：**
- Closing the Loop for Robotic Grasping: A Real-time Approach (2018)
- Contact-GraspNet: Efficient 6-DoF Grasp Generation (2021)
- GPD: Grasp Pose Detection in Point Clouds (2017)

**对比：**
| 方法 | 输入 | 实时性 | 稀疏鲁棒性 | 通用性 |
|------|------|--------|-----------|--------|
| GPD | 点云 | 慢（5-10s）| 差 | 高 |
| Contact-GraspNet | RGB-D | 中（1-2s）| 好 | 高 |
| GG-CNN | 深度图 | 快（<0.1s）| 中 | 中 |
| 几何方法 | RGB/点云 | 快（<0.1s）| 中 | 低 |

---

## 实施计划

**短期（本次调试）：**
1. ✅ 诊断 GPD 失败原因（完成）
2. ⏳ 测试 `--relaxed --auto-workspace`（进行中）
3. ⏳ 如果仍失败，实现简单几何方法

**中期（本周）：**
- 实现 D435i 近距离采集
- 集成简单几何抓取规划
- 完整流程：GPD 粗定位 → D435i 精细规划 → 视觉伺服执行

**长期（研究方向）：**
- 评估 Contact-GraspNet 或 AnyGrasp
- 构建多模态抓取系统（点云 + RGB + 触觉）

---

**最后更新：** 2026-10-26  
**相关文件：**
- GPD 主链：`/ws/scripts/real_grasp.zsh`
- 视觉伺服：`/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_*.py`
- 完整流程：`/ws/tools/arm_visual_servo_external/src/command/10_gpd_servo_grasp.sh`
