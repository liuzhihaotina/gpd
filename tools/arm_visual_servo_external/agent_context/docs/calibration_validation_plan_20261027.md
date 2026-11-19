# 厂家标定有效性验证规划（不动机械臂）

状态：`SUSPENDED_BY_USER_AFTER_C0A_C1`  
用户决定（2026-10-27）：厂家资料是当前能提供的最精确数据；不再做 C0b/C2/C3/C4 标定验证。C0a/C1 结果保留；绝对物理精度仍未验证。后续精度策略改为相对视觉伺服，不再依赖绝对手眼精度证明。  
适用范围：Aurora930 外接视觉伺服链。  
D435i 是另一条相机链，**禁止把 Aurora 厂家 hand2cam 套到 D435i**，也禁止混用内参/外参。

关联：

- 调研结论：`precision_grasping_research_20261027.md`
- 目标架构：`optimal_arbitrary_grasp_architecture_20261027.md`
- 跨物体抓取总规划：`/ws/docs/真机/跨物体自主抓取完整规划.md`
- 当前状态：`current_status.md`

## 一句话

先确认“厂家标定是否真的生效、是否对应当前相机/安装、裸标定链在静止单姿态下是否与已知目标一致”；  
**不做运动、不做多姿态手眼求解、不改矩阵、不用平面校正凑结果。**

## 当前事实

### 用户报告

- 之前自标定误差大；已弃用。
- 已改回厂家精准标定。
- 要求先验证标定有效性，不动机械臂。

以上是用户报告，尚未形成独立证据。

### 仓库副本仍是旧自标定

以下文件当前仍是旧矩阵：

- `/ws/docs/真机/received/camera_info.yaml`
- `/ws/tools/arm_visual_servo_external/data/calibration/extrinsics/camera_info_from_robot.yaml`
- `/ws/docs/真机/tmp/plan/calibration_archive/aurora930_camera_info_baseline_20261017_112028.yaml`

旧矩阵：

```text
[-0.055628,  0.119888,  0.991228, -0.105594]
[-0.991219, -0.125908, -0.040400,  0.007344]
[ 0.119960, -0.984771,  0.125839,  0.034981]
[ 0,         0,         0,         1       ]
```

因此：**必须只读确认机器人上实际生效的 `hand2cam_tf_matrix`，不能拿仓库副本当已切换证据。**

### 厂家标定来源

- 机器人路径：`/home/ubuntu/software/hand2cam_tf_matrix_software/calibration/config/nuw.npz`
- 本机镜像：`/tmp/ArmPiUltra/software/hand2cam_tf_matrix_software/calibration/config/nuw.npz`
- 样本：68 组机械臂位姿 / 相机位姿对
- 求解器：`hand2cam_tf_matrix_software/calibration/handeye_calibration.py`（Tsai AX=XB 风格）
- 数据字段：`hand (68,6)`、`cam (68,6)`、`pulse (68,6)`

注意：`nuw.npz` 只有位姿对，**没有相机内参 K/D**。  
厂家 hand2cam 必须与当时使用的 K/D、分辨率、畸变模型配套；内参来源不明时不能直接宣布有效。

厂商采集脚本使用的是实时 `/depth_cam/rgb/camera_info` 的 K/D 和 **25 mm AprilTag（tag_id=100）**。  
复现或物理验证时必须确认同一 topic、分辨率、tag family/size；显示窗口的 640×400 缩放不是检测输入，不能拿显示尺寸当标定分辨率。

### 声称的厂家矩阵

来自 `/ws/factory_calibration_comparison.md`，数值为四舍五入，需在 C1 离线复核：

```text
[-0.0326, -0.0332,  0.9989, -0.0652]
[-0.9833,  0.1803, -0.0261, -0.0479]
[-0.1792, -0.9831, -0.0385,  0.0790]
[ 0,        0,       0,       1       ]
```

与旧自标定对比：

```text
平移差：X +40.4 mm，Y -55.2 mm，Z +44.0 mm
平移差范数：约 81.4 mm
旋转差：约 19.7°
```

这不是“小偏置”，是两套不同标定。单姿态粗检即可区分；但不能只凭差异大就判定厂家正确，仍需 C1/C2。

### 旧平面校正不能用于本次验证

`/ws/docs/真机/tmp/data/perception_plane_correction_v1.json`：

```text
scale ≈ 1.089565
rotation ≈ -0.557°
translation ≈ [-59.585, +24.333] mm
```

该文件是在旧自标定链上拟合的二维相似变换。  
**验证期间禁止：**

- 给 `perception_to_base.py` 传 `--plane-correction`；
- 用旧平面校正后的结果判断厂家标定；
- 重新拟合平面校正去“通过”验证；
- 用 `OFFSET`、手动 XY 补偿、旧成功脉冲修正结果。

厂家标定通过后，旧平面校正应视为**失效**，需要新数据集重新评估；不能继续沿用。

代码默认路径也会加载它：

- `run_online_perception_plan_readonly.py` 的 `--plane-correction` 默认指向
  `perception_plane_correction_v1.json`；
- `prepare_perception_high_stage.py` 要求 `validation_accepted=true`。

因此 C2/C3 验证必须使用**不加载**平面校正的 raw 转换路径；不能沿用默认在线规划脚本。

### 单姿态验证的边界

不动机械臂时：

- 只能验证**当前姿态、当前目标位置**下 raw 链是否一致；
- 不能验证工作区各位置、各姿态、旋转误差、回差；
- 不能证明完整手眼标定；
- 不能据此授权下降/闭爪/抓取。

本计划通过后的状态只能标记为：

```text
SINGLE_POSE_CONSISTENCY_PASS
```

不是 `HANDEYE_VALIDATED`。

## 禁止项

本轮全部阶段：

- 不发布 `/servo_controller`；
- 不读/写 `/dev/rrc`；
- 不做 home、下降、抬升、闭爪、开爪、腕转；
- 不修改 `camera_info.yaml`、`hand2cam`、TF、launch；
- 不覆盖厂家标定文件；
- 不自动重试、不自动恢复、不盲目反向；
- 不用历史成功抓取 pulse 当当前参考；
- 不用命令缓存/FK 冒充硬件实测；
- 不把单姿态 PASS 写成全工作区标定通过。

C2–C4 需要相机取流和只读 FK；属于 live 读取，需单独确认只读授权。  
C0a/C1 完全离线，不需要机器人。

## 证据等级

| 等级 | 内容 | 本轮允许 |
|---|---|---|
| E0 | 文件来源、哈希、相机序列号、安装/分辨率/内参身份 | 是（C0） |
| E1 | 68 组厂家位姿离线复算、留出残差、可观测性 | 是（C1，纯离线） |
| E2 | 静止单姿态已知目标物理一致性 | 是（C2，只读，需授权） |
| E3 | 静止重复性/噪声/时间戳一致性 | 是（C3/C4，只读，需授权） |
| E4 | 多姿态手眼/TCP/工作区验证 | **否；需另行动作授权** |

## 阶段

推荐执行顺序：

```text
C0a（离线 provenance）
→ C1（离线 68 组复算）
→ C0b（只读生效配置）
→ C2（静止单姿态物理检查）
→ C3（坐标链/内参/深度）
→ C4（静止重复性）
→ C5（判定）
```

C0b 可以提前做，但不得因为等待 live 授权而阻塞 C0a/C1 的离线审计。

### C0a：本地 provenance（零机器人）

目标：确认“厂家标定”文件、版本、哈希和归属；确认仓库副本与机器人副本不是同一份。

动作：

1. 计算并记录 SHA256：
   - `nuw.npz`
   - `handeye_calibration.py`
   - 当前 `camera_info.yaml`（仓库副本）
   - 旧基线 `aurora930_camera_info_baseline_20261017_112028.yaml`
   - 旧平面校正 `perception_plane_correction_v1.json`
2. 记录 `nuw.npz` 的 68 组样本统计：平移/旋转跨度、重复姿态、异常值。
3. 记录相机序列号、镜头、分辨率、安装方式、标定日期；确认厂家标定对应的相机与本项目当前相机是否同一台。
4. 记录厂商采集条件：`/depth_cam/rgb/camera_info`、25 mm AprilTag、tag_id=100、图像分辨率；当前链路是否一致。
5. 检查是否存在厂家 K/D 文件；没有则标记 `FACTORY_INTRINSICS_MISSING`。
6. 记录旧自标定与声称厂家矩阵的差异（约 81.4 mm / 19.7°）。

产物：

```text
agent_context/data/calibration_validation_20261027/c0a_local_provenance.json
```

通过条件：

- 所有文件可定位、可哈希；
- `nuw.npz` 样本数与字段完整；
- 明确回答“厂家标定对应哪台相机/哪套安装”；
- 若无法确认归属 → `HOLD`，不得进入 C1 结论。

### C0b：机器人实际生效配置（只读，无运动）

目标：确认机器人当前真正使用的 `hand2cam`、K/D、TF 来源；确认没有重复 TF 覆盖。

只读检查：

1. `camera_info` 话题中的 `K/D/P/frame_id`、分辨率、时间戳；
2. 实际生效的 `hand2cam_tf_matrix` 来源（参数/文件/launch）；
3. 矩阵方向约定：camera→endpoint 还是 endpoint→camera；用已知点/方向做符号检查；
4. `/tf_static` 中同一父子 frame 是否有多个发布者；
5. `depth_camera_link`、RGB optical、depth optical、registered cloud 的 frame 关系；
6. 当前 servo 命令缓存/反馈只作为 FK 输入，标记“非硬件实测”。

禁止：启动/重启驱动、改 launch、改 TF、发运动命令。

产物：

```text
agent_context/data/calibration_validation_20261027/c0b_live_effective_config.json
```

通过条件：

- 生效矩阵与声称厂家矩阵一致，或差异有明确来源；
- 无重复 TF 覆盖；
- 内参与分辨率匹配；
- 若仍读到旧自标定 → `HOLD`，先修配置，不进入 C2。

### C1：厂家 68 组位姿离线复算（零机器人）

目标：验证“声称厂家矩阵”是否真能从 `nuw.npz` 复现，并检查解的可观测性/留出残差。

动作：

1. 用厂家 `handeye_calibration.py` 在隔离环境复算全 68 组，得到复算矩阵；
2. 用独立实现（纯 NumPy 或固定版本依赖）交叉复算全 68 组；
3. 另做 52 训练 / 16 留出，或 leave-one-out；留出只用于残差/稳定性，不用子集解去要求等于全量矩阵；
4. 报告：
   - 全 68 组复算矩阵 vs 声称厂家矩阵的平移/旋转差；
   - 矩阵正交性、行列式、单位尺度；
   - `hand2cam` 方向约定检查；
   - 留出 AX=XB 残差；
   - 旋转轴多样性、条件数、退化姿态；
   - 异常样本/重复样本。
5. 不得用留出结果反向调参后仍称“留出”。

环境注意：厂家脚本依赖 `transforms3d`；当前 `/ws` 系统 Python 未安装，且
`numpy`/`scipy` 版本不匹配。C1 必须在隔离 venv 中运行，或用纯 NumPy
独立实现；不要 pip 污染系统环境。

产物：

```text
agent_context/data/calibration_validation_20261027/c1_factory_solver_audit.json
```

初始门槛：

- 复算 vs 声称矩阵：平移 ≤2 mm、旋转 ≤0.5°；
- 留出残差只报告，不设“通过即物理准确”；
- 若复算差异 >5 mm 或 >1°，或条件数/姿态多样性不足 → `HOLD`。

注意：C1 只证明“矩阵与这 68 组位姿自洽”，**不证明当前相机安装的物理精度**。

### C2：静止单姿态已知目标物理一致性（只读，无运动）

目标：在当前姿态下，用 raw 厂家标定把已知目标从相机系变到 base，和物理量测比较。  
这是本轮唯一能接近“标定是否真的对”的物理检查。

准备：

- 用户准备固定标定板/25 mm AprilTag 或已知尺寸刚性目标，放在当前视野内；
- 目标位置用桌面网格/直尺/卷尺独立量测，记录量测不确定度；
- 相机、机械臂、桌面不动；相机已启动并稳定；
- 记录当前 servo 命令缓存/FK，但标记非实测；
- 相机预热后采集 10–30 帧 RGB-D。

FK 来源门槛：

- 首选同姿态新鲜硬件六轴；
- 若只能拿到命令缓存 FK，输出只能标记 `CACHE_FK_DIAGNOSTIC`，**不得判**
  `SINGLE_POSE_CONSISTENCY_PASS`；
- 采集期间缓存变化、存在未完成动作、或无法证明静止 → `HOLD`。

计算：

```text
T_base_cam = T_base_endpoint(FK) × hand2cam
p_base = T_base_cam × p_camera
error = p_base - p_truth
```

对照：

1. 厂家矩阵，raw，不启用 plane correction；
2. 旧自标定矩阵，raw；
3. 可选：旧平面校正仅作诊断对照，不作为通过依据。

产物：

```text
agent_context/data/calibration_validation_20261027/c2_single_pose_check.json
```

初始门槛：

- 粗检：厂家 raw 误差 ≤10 mm（目的：区分 81 mm 级错误）；
- 厂家 raw 应明显优于旧矩阵；
- 若目标量测不确定度 >5 mm，结论只能 `INCONCLUSIVE`；
- 若厂家 raw 误差 >10 mm，或比旧矩阵更差 → `HOLD`，先查 C0/C3，不调矩阵；
- 若 FK 只能来自命令缓存，最高状态为 `CACHE_FK_DIAGNOSTIC`。

限制：

- 单姿态不能验证旋转/工作区；
- 不能把误差拟合成新的 `OFFSET` 后宣布通过；
- 不能用平面校正把误差压到门槛内。

### C3：坐标链/内参/深度一致性（只读，无运动）

目标：排除“矩阵没错，但 RGB/深度/点云/内参链错”的假失败。

检查：

1. RGB 与 depth 的 frame、分辨率、时间戳；
2. K/D/P 是否与实际图像匹配，是否重复应用畸变；
3. registered cloud 与 RGB 的对应关系；
4. 固定目标角点在 RGB 的重投影误差；
5. 深度平面/尺度与物理量测的偏差；
6. 重复 TF、单位变换、驱动外参是否覆盖。

产物：

```text
agent_context/data/calibration_validation_20261027/c3_chain_check.json
```

初始门槛（可按实测噪声修订，但需书面理由）：

- RGB 重投影中位 ≤2 px，95% ≤5 px；
- 深度平面/尺度残差 ≤3 mm；
- 无重复 TF 或未解释的 frame 变换；
- 不通过 → `HOLD`，不得进入抓取模型评估。

### C4：静止重复性/噪声（只读，无运动）

目标：确认单姿态误差不是随机噪声/时间漂移/预热造成。

动作：

- 同一姿态、同一目标，连续 10–30 帧；
- 记录目标像素中心、深度、板位姿、时间戳；
- 分预热段/稳定段；
- 不改任何参数。

产物：

```text
agent_context/data/calibration_validation_20261027/c4_repeatability.json
```

初始门槛：

- 像素中心标准差 ≤0.5 px；
- 深度中位数标准差 ≤1.5 mm；
- 稳定段无 >1 px 单调漂移；
- 超门槛 → `HOLD`，先查相机/曝光/安装/时间同步。

### C5：判定

| 结果 | 条件 | 状态 |
|---|---|---|
| 通过单姿态 | C0a/C0b/C1/C3/C4 通过；C2 厂家 raw ≤10 mm、优于旧矩阵，且 FK 不是纯命令缓存 | `SINGLE_POSE_CONSISTENCY_PASS` |
| 只有缓存 FK | C2 其它通过但 FK 仅命令缓存 | `CACHE_FK_DIAGNOSTIC` |
| 离线通过、物理未验 | C1 通过；C2 未做/无授权 | `OFFLINE_ONLY` |
| 厂家不如旧标定 | C2 厂家误差 > 旧矩阵，或 >10 mm | `HOLD_FACTORY_NOT_BETTER` |
| 生效配置不明 | C0b 读到旧矩阵/重复 TF/内参不明 | `HOLD_PROVENANCE` |
| 深度/坐标链失败 | C3 超门槛 | `HOLD_CHAIN` |
| 噪声/漂移失败 | C4 超门槛 | `HOLD_REPEATABILITY` |
| 目标量测太粗 | 量测不确定度 >5 mm | `INCONCLUSIVE` |

任何 `HOLD`：

```text
停止；不重试；不自动改矩阵；不启用平面校正；人工检查
```

## 本轮之后（未授权）

只有 `SINGLE_POSE_CONSISTENCY_PASS` 后，才提议下一步：

1. **E4 多姿态手眼验证**（需动作授权）
   - 固定标定板；
   - 15–20 个姿态，至少 5 个留出；
   - 目标：留出位置最大 ≤5 mm、RMS ≤3 mm、旋转 ≤2°；
   - 覆盖预定工作区；未覆盖区域不外推。
2. **TCP/开口标定**
   - 量块/外部 XYZ；
   - TCP ≤3 mm；开口预测 ≤2 mm；
   - 回差/方向相关迟滞单独报告。
3. **2.5D 抓取离线基线**
   - GR-ConvNet/GG-CNN vs GPD；
   - 5-DOF IK 可达率、开口通过率、深度缺失拒绝率。
4. **监督真机 top-down 试抓**
   - 每类 5 位置 × 3 次；
   - 先预抓取，不直接下降；
   - 抬升验证后再谈搬运。

## 执行记录（2026-10-27）

C0a + C1 已执行。结果目录：

```text
agent_context/data/calibration_validation_20261027/
```

结果：

- 仓库 `aurora930_ros2_pcd_bridge/camera_info.yaml` 已提交厂家矩阵（commit `7f22ef6`）。
- 该矩阵由厂家 `handeye_calibration.py` 从 `nuw.npz` 68 组位姿**精确复现**：
  - 平移差 `6.35e-13 mm`
  - 旋转差 `0°`
- 但 68 组位姿本身在毫米级不自洽：
  - 全部 pair：中位 `18.89 mm / 4.80°`，p95 `46.59 mm / 13.00°`
  - 52/16 留出：中位 `17.93 mm / 5.06°`
  - leave-one-out：中位 `19.06 mm / 4.82°`
- 独立四元数求解器与厂家矩阵相差 `15.63 mm / 5.27°`，残差相近。
- 旧矩阵在同一 68 组数据上的残差中位 `26.41 mm / 7.68°`；厂家相对更好，但仍非毫米级自洽。
- C0a 仍为 `PARTIAL_PROVENANCE`：缺相机序列号/安装几何、厂家 K/D、live 生效值；commit 声称的 `camera_info.yaml.user_backup` 不存在。
- C1 仅为 `OFFLINE_AUDIT_COMPLETE_WITH_WARNINGS`；**不证明物理精度**，`deployment_allowed=false`，`c2_required=true`。

状态：`C0A_PARTIAL_C1_OFFLINE_WARN`。  
2026-10-27 用户决定：停止后续标定验证，接受厂家数据为最佳可用输入；不再执行 C0b/C2。绝对物理精度仍未验证，后续以相对视觉伺服/侧视校验实现抓取精度。

## 产物目录


```text
agent_context/data/calibration_validation_20261027/
  c0a_local_provenance.json
  c0b_live_effective_config.json
  c1_factory_solver_audit.json
  c2_single_pose_check.json
  c3_chain_check.json
  c4_repeatability.json
  summary.json
```

要求：

- 每份 JSON 带 `schema`、`created_utc`、`status`、`motion_sent=false`、`matrix_written=false`；
- 保存输入文件 SHA256；
- 保存原始帧/检测结果的可追溯路径；
- 不存 SSH 密码、token、私钥、`.env`。

## 开放问题

1. 厂家 68 组标定对应哪台相机、哪个镜头、哪个安装位置？
2. 机器人当前实际生效的 `hand2cam` 是厂家矩阵还是旧矩阵？
3. 是否存在重复 TF 发布者覆盖 `depth_camera_link`？
4. 厂家标定使用的 K/D 文件在哪里？分辨率/畸变模型是否与当前一致？
5. 旧平面校正是否仍在任何脚本默认路径中被自动加载？
6. 当前相机是 Aurora930 还是 D435i？两者不能混链。

这些问题未答清前，不进入抓取模型替换和真机动作。
