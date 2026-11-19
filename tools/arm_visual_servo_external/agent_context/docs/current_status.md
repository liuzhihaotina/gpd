# Current status

## Goal

Implement verifiable RGB-led visual-servo grasping for Aurora930. RGB drives
high-position alignment; depth and independent clearance evidence gate descent.

## Completed offline

- RGB离线基线审查已产出确定HOLD：归档图有物体与截断夹爪代理，
  但缺同会话单调时钟RGB采集记录及六轴真实顺序读数；
  `agent_context/data/visual_baseline_archived_v1/result.json`。
  metadata自填最多`STRUCTURAL_BASELINE_REVIEW_ONLY`，无来源认证。
- 动作前后RGB/六轴结构审查已输出确定HOLD：缺前状态、另行授权的高位
  单脉冲动作记录、后状态与新RGB；见
  `agent_context/data/visual_action_pair_archived_v1/result.json`。
  `local_image_response.py`仅评估数值拟合；调用者自填source绝不认证真实
  动作/测量或产出可执行Jacobian。
- 高位tracking提案仅接受同帧live时间、顺序六轴及图像晚于状态；
  调用者标注的live来源不能认证动作，也不能授予执行许可。
- Position-only static Owner core: ID6→5→4→3→2→1, one query each.
- CRC fault latching, constructor rollback, receiver close/join handling.
- Process identity, visible-fd observation, cooperative lock, ledger and
  handover policy models.
- Fake Owner lifecycle and archived SDK/fake-serial regression.
- Static control-plane helper + fake SSH runner → Unix socket FakeOwner chain:
  six synthetic ID6→1 replies or HOLD, with close verification.
- Host-side read-only process/fd evidence observer now exists; it never grants
  serial-open permission and cannot attest loaded Python module identity.
- Control plane is explicitly host-side `pi`; Owner scope is container-side
  `ubuntu`/zsh. Container-only `/proc` is not whole-host evidence.
- 仅在本地regular-file假总线上，新增持有账本锁和观测pidfd的
  长驻只读Unix socket原型（30秒上限，超时HOLD）；peer UID检查不是操作员认证，真实
  `/dev/rrc`租约硬拒绝，不能据此执行交接或静态读取。
- 生产入口`build_backend()`、`ProductionRemoteAdapter()`、
  `build_remote_ops()`/`RemoteOpsSSH()`及非合成
  `StaticControlHelper()`均硬拒绝；自填review/hash/布尔位无法启用IO。

## Not completed

- Reviewed production HostOps that checks host-wide process/fd ownership,
  quiesces original driver, starts a parked child, and supervises exit.
- Approved helper/Owner deployment and authenticated live open/read path.
- Real remote end-to-end static read.
- Fresh six-axis hardware snapshot bound to a new RGB frame.
- Matched action-before/action-after RGB dataset and local visual Jacobian.
- High-position visual convergence, clearance verification, descent or grasp.
- Factory calibration live provenance and single-pose validation: planned, not
  executed; no motion authorized.

## Evidence boundary

Latest local regression: 395 tests passed. Current fake remote acceptance:
`agent_context/data/fake_remote_static_chain_v8/result.json` (four scenarios,
normal `FAKE_REMOTE_STATIC_CHAIN_PASSED`; failure paths HOLD). Tests use a
fake SSH runner, local Unix socket, regular-file fake bus and synthetic images.
Older review archive hashes are archival only: source files changed after that
review, so they do not certify current import closure.
Separate earlier real SSH invocations performed only host-side read-only
`/proc` and `stat('/dev/rrc')` observations (one via `sudo -n`), including
parent-chain metadata. No serial open, hardware query, process signal,
ROS launch or motion. Scans returned HOLD; no static read attempted.

Current visual proxy from archived RGB:

```text
object center          ≈ (407.59, 262.44) px
fingertip proxy midpoint ≈ (393.95, 390.14) px
proxy error            ≈ (+13.65, -127.70) px
```

Proxy touches image boundary. It is not contact geometry or clearance evidence.

## 最新进展（2026-10-26）

### GPD + 视觉伺服集成

✅ **完成：**
1. 修改 `real_grasp.zsh` 支持 `--stop-at-pregrasp`
2. 实现常驻视觉伺服节点（`resident_servo_node.py`）
3. 硬件到位等待机制（`hw_arrival_timeout`）
4. 视觉伺服 2 周期收敛（误差 0.03，26 倍改善）
5. 完整流程脚本 `10_gpd_servo_grasp.sh`（待测试最后阶段）

⚠️ **当前问题：**
- GPD 在稀疏点云（97 点）上生成 0 个抓取候选
- 物体：2.6×2.2×1.0 cm，点云密度不足
- 详见 `sparse_pointcloud_grasp_solutions.md`

🔄 **进行中：**
- 测试放宽 GPD 参数（`--relaxed --auto-workspace`）
- 规划 D435i 近距离精细抓取方案

---

## 2026-10-27 标定回退与验证（C0a/C1 已执行；用户停止验证）

用户报告：已弃用旧自标定，改回厂家 68 姿态 Tsai 标定。  
仓库已提交厂家矩阵：`aurora930_ros2_pcd_bridge/camera_info.yaml`，commit `7f22ef6`。

### 已完成

- 厂家矩阵由 `handeye_calibration.py` 从 `nuw.npz` 68 组位姿**精确复现**：
  平移差约 `6.35e-13 mm`，旋转差 `0°`。
- 厂家矩阵 vs 旧矩阵：平移差约 `40.4 / -55.2 / 44.1 mm`，范数约 `81.4 mm`；
  旋转差约 `19.7°`。
- C0a：`PARTIAL_PROVENANCE`。已确认文件哈希、68 组字段、committed matrix、
  Aurora 640×400 本地代码/归档 camera_info 链；仍缺相机序列号/安装几何、
  厂家 K/D、live 生效值。
- C1：`OFFLINE_AUDIT_COMPLETE_WITH_WARNINGS`。矩阵复现通过，但 68 组位姿
  在毫米级不自洽：
  - 全部 pair：中位 `18.89 mm / 4.80°`，p95 `46.59 mm / 13.00°`
  - 52/16 留出：中位 `17.93 mm / 5.06°`
  - leave-one-out：中位 `19.06 mm / 4.82°`
  - 独立四元数求解器 vs 厂家矩阵：`15.63 mm / 5.27°`
  - 旧矩阵同数据残差中位 `26.41 mm / 7.68°`；厂家相对更好，但仍非毫米级自洽。
- 结果：`C0A_PARTIAL_C1_OFFLINE_WARN`；`physical_accuracy_validated=false`，
  `deployment_allowed=false`。
- 2026-10-27 用户决定：厂家资料是当前能提供的最精确数据；停止 C0b/C2/C3/C4
  标定验证，接受厂家标定为最佳可用输入。绝对精度仍未验证，不再追求绝对
  标定证明；后续精度改由相对视觉伺服 + D435i 侧视校验实现。`validation_suspended_by_user=true`。

### 未完成但已停止

- C0b：机器人实际生效的 `hand2cam`、K/D、TF 发布者未只读确认。
- C2：静止单姿态已知目标物理一致性未做。
- C3/C4：坐标链/内参/深度、静止重复性未做。
- 以上由用户决定停止；结果保留，不再作为当前阻塞。
- 厂家 K/D 文件、相机序列号、安装几何未确认。
- commit 声称的 `camera_info.yaml.user_backup` 不存在；旧矩阵仍保存在
  `docs/真机/received/camera_info.yaml` 和 calibration extrinsics 副本。
- 旧 `perception_plane_correction_v1.json`（scale≈1.0896，t≈[-59.6,+24.3] mm）
  基于旧链，禁止用于验证；`run_online_perception_plan_readonly.py` 默认仍会加载。

### 后续策略

不再做绝对标定验证。厂家矩阵仅用于粗定位/预抓取；最终精度由：

```text
腕部相机相对视觉伺服（IOBVS/IBVS）
→ D435i 侧视夹爪-物体对齐/开合校验
→ 短距离末端下降 + 夹爪接触停止
→ 抬升前后侧视确认
```

C1 的 18.9 mm / 4.8° 残差是**输入数据自洽性警告**，不再作为继续验证的阻塞；
但也不得把厂家矩阵宣称为毫米级真值。多姿态、TCP、下降、闭爪仍需按动作授权。

### 目标架构（2026-10-27）

`docs/optimal_arbitrary_grasp_architecture_20261027.md`：

```text
Aurora 全局 RGB-D + 平面/聚类/OBB
→ 解析 top-down 候选 + GPD 兜底
→ 5-DOF 严格 IK/碰撞/开口过滤
→ 厂家矩阵只做粗定位到预抓取
→ 腕部 Aurora 相对视觉伺服
→ D435i 侧视夹爪-物体对齐/校验
→ 短降 + 夹爪位置 plateau 停止
→ 抬升前后侧视确认
```

首要清理：`gpd_pose_to_arm.py` 旧 `OFFSET=[+0.010,+0.009,-0.069]`、旧平面校正默认加载。  
这些旧补偿会抵消厂家矩阵，必须在新链中删除/置零。


结果与计划：

- `docs/calibration_validation_plan_20261027.md`
- `docs/precision_grasping_research_20261027.md`
- `data/calibration_validation_20261027/summary.json`
- `data/calibration_validation_20261027/c1_factory_solver_audit.json`
- `data/calibration_validation_plan_v1.json`

---

## 2026-10-27 Phase 0/1 离线基线

无机器人接触、无 SSH、无运动、无矩阵写入。

### Phase 0 清理（主要污染已清）

- `gpd_pose_to_arm.py`：删除旧 `OFFSET=[+0.010,+0.009,-0.069]`；
  改为显式 `tool_offset`，默认 `(0,0,0)`；两份路径同 inode，改一处即两份。
  新增回归测试 `tests/test_gpd_pose_offset.py`。
- `grasp_after_servo.py`：`--descend`、`--grip` 改为必填；不再默认 30 mm / 500
  脉冲，避免任意物体继承红木块旧值。
- `run_online_perception_plan_readonly.py`：`--plane-correction` 改为可选，
  默认不加载旧 `perception_plane_correction_v1.json`。
- `plan_perceived_grasp.py`：无 plane correction 时使用 raw
  `center_base_m`，输出 `center_source`；显式 correction 仍按原验证门拒绝。
- 已用离线报告验证 raw 路径可生成计划；未连接机器人。
- 未完成：`T_tool_tcp` 独立配置、Aurora/D435i frame/topic/time 统一、旧成功
  pulse 归档；不阻塞 Phase 2 离线候选，但真机前必须收口。

### Phase 1 OBB 离线基线

新增：

- `src/arm_visual_servo_external/vision/object_geometry.py`
- `src/arm_visual_servo_external/tools/audit/obb_baseline.py`
- `src/arm_visual_servo_external/tools/audit/obb_overlay.py`
- `tests/test_object_geometry.py`

管线：

```text
PCD → RANSAC 支撑平面（法向朝相机）
→ 高度带 → 体素聚类 → 2D 凸包/min-area rectangle
→ OBB：中心/顶面中心/长短轴/宽深高/yaw
```

真实归档 PCD 结果（`agent_context/data/obb_baseline_20261027/`）：

| PCD | 结果 | 观测 OBB | 质量 |
|---|---|---|---|
| `aurora930_1790344766_778000000.pcd` | `NO_OBJECT` | - | 红块无深度，正确拒绝 |
| `aurora930_1791375733_092000000_raw.pcd` | `OK` | 6.3 × 5.3 × 28.6 mm | `sparse_points_lt_300`, `short_side_lt_8mm` |
| `aurora930_1790821974_406000000_raw.pcd` | `OK` | 28.8 × 26.8 × 28.6 mm | 无 flag；与红块顶面吻合 |

关键发现：

1. 干净深度时 OBB 可用，顶面框与红块吻合。
2. 红块深度常见只有 166 点、约 6 × 5 mm 顶面小片；不能当抓取宽度。
3. 有些 PCD 完全没有物体高度簇；`NO_OBJECT` 是正确结果，不是选桌面/夹爪。
4. 修正过平面法向符号：法向朝相机原点，`height = n·p + d` 为正；否则红块高度为负、会选桌面纹理。
5. 选择分数改为 `height × (1 + 0.05·sqrt(points))`，避免大桌面纹理压过高物体。
6. 高度是“支撑面到观测顶面”，不等于缺失侧面时的完整物理高度。

回归：**395 tests passed**（含 OBB/offset/target seed/ROI/候选生成测试）。

### 2026-10-27 D435i 斜视修正复采

用户调整 D435i 斜视后，重新采集并做红块 OBB 重复性：

```text
HTML: /ws/docs/真机/tmp/data/d435i_raw_cloud_20261027_101859.html
数据: agent_context/data/d435i_view_20261027/
```

| 指标 | 结果 |
|---|---|
| 深度有效 | 336,347 / 407,040 = 82.6% |
| 红块深度有效 | 89.2% |
| 红块中位深度 | 239 mm |
| 红块点云 | 6,399 点 |
| OBB | 32.2 × 28.1 × 30.0 mm |
| quality flags | 无 |
| 4 帧顶面中心重复 | std ≤0.45 mm；范围 ≤1.3 mm |
| 宽/高重复 | std <1 mm |

结论：

1. 当前斜视对红块 OBB 稳定，深度恢复不再是全局硬阻塞。
2. 盲选 `best` 会选到约 77 mm 高的机械臂/插排簇；必须加红块 mask/ROI
   或 target seed。
3. D435i 只在 camera frame 使用，不做 base 变换；Aurora 仍负责 base 全局 OBB。
4. 不默认全场景多帧；只有稀疏 Aurora/新物体失败时按目标重观测。

### Target seed/ROI 已实现

`object_geometry.py` 新增：

- `project_camera_points` / `project_obb_top`
- `select_target_row(rows, K, seed_uv=... | roi_uv=...)`
- 投影顶面矩形包含 seed → 选簇；否则最近顶面中心在阈值内 → 选簇并标 warning；
  超阈值 → `TARGET_NOT_FOUND`。
- ROI 按投影顶面重叠率选择；低于阈值拒绝。

`obb_baseline.py` 新增：

```text
--camera-k FX FY CX CY
--target-seed U V
--target-roi U0 V0 U1 V1
--target-max-distance-px
--target-min-roi-overlap
```

当前 D435i 红块验证：

```text
--target-roi 340 235 460 360
→ cluster 2, 6,340 pts, 32.3 × 28.0 × 29.7 mm, flags [], overlap 1.0

--target-seed 405 265
→ cluster 2, seed_inside=true, distance 1.19 px

--target-seed 10 10 --target-max-distance-px 10
→ TARGET_NOT_FOUND, rc=2
```

盲选问题已收口：目标必须显式给 seed/ROI；全局 `best` 仅保留诊断用途。

### Phase 2A 候选生成已实现（几何过滤）

新增：

- `src/arm_visual_servo_external/planning/grasp_candidates.py`
- `src/arm_visual_servo_external/tools/audit/grasp_candidates.py`
- `tests/test_grasp_candidates.py`

能力：

```text
base-frame OBB
→ 长/短轴 yaw（平行夹爪 180° 对称；近方形折叠 90°）
→ pitch {40,45,50,55}
→ 夹爪开口 + 4 mm margin
→ 桌面间隙 / 可选径向-z workspace / OBB quality flag
→ base-frame grasp + pregrasp 候选
```

边界：

- 只做几何候选与粗过滤；
- **不做 SDK strict IK、关节限位、路径碰撞**；
- 每个候选显式 `ik_status=NOT_EVALUATED`；
- 不接机器人，不发运动。

演示数据：

```text
agent_context/data/grasp_candidates_20261027/
```

使用归档红块 base 中心和已知 28 mm 尺寸，得到 4 个候选（pitch 40/45/50/55），
宽 28 mm，开口 32 mm，pregrasp z=0.1286 m；`ik_status=NOT_EVALUATED`。

### SDK IK 已找到并验证（只读）

机器人容器内现有完整 SDK：

```text
/home/ubuntu/ros2_ws/install/kinematics/lib/python3.10/site-packages/kinematics/
  inverse_kinematics.so
  forward_kinematics.so
  transform.py
```

只 import + `get_ik`，不启动 ROS 节点、不调 service、不发布 `/servo_controller`：

- 已知 home 目标 `[0.131123,0,0.101641] / 57.55°` → pulse
  `[500,600.36,825.41,110.26,500]`，对历史 `[500,600,825,110,500]`。
- 已知 x+69 目标 `[0.199783,0,0.101343] / 50°` → pulse
  `[500,506.14,791.89,202.42,500]`，对历史 `[500,505,790,201,502]`。
- 说明包与机器人模型一致；连续值/取整有约 1–2 pulse 差异。

### Phase 2B 首次 strict IK 探测

用 `src/command/13_ik_check_candidates.py` 对 demo 候选做纯 IK：

```text
candidate center, pregrasp 60 mm：4 → 0 通过
candidate center, pregrasp 30 mm：4 → 2 通过（pitch 45/40）
tool-offset endpoint, 30 mm：     4 → 0 通过
```

远目标 `r≈0.276 m` 时，60 mm 高位预抓取对 pitch 40–55 全部无解；30 mm 中心模式
才通过。但接入经验工具向量 `END_TCP_M` 后，endpoint 移到 `r≈0.326 m`，4 个候选
全部 strict IK 失败。说明“中心 2/4”不是有效抓取计划；当前红块位置对实际 TCP
太远。

用归档 `trial13_approx_base` 做一个近点 demo（同样 28 mm、30 mm pregrasp、
同一 `END_TCP_M`）：无关节余量阈值时 **3/4** 通过（pitch 55/50/45，40 被拒）；
加保守 **80 pulse** 关节余量后只剩 **pitch 55 一个**（grasp 余量 102，
pregrasp 余量 188）。再做 30/45/60 mm 多档 pregrasp × pitch 40–55：
12 个几何候选，**3 个 strict IK 通过**，全部是 pitch 55（三档 clearance 都过）；
pitch 50/45/40 均因抓取关节余量不足被拒。说明“候选 → tool endpoint →
SDK strict IK”链路已打通；`END_TCP_M` 仍只是经验向量，不是通用验证的
`T_tool_tcp`。

### 下一步：Phase 2B 完整化

```text
确定通用 T_tool_tcp（不是只对红块的经验 END_TCP_M）
→ 多档 pregrasp 已跑通；补 ID2 映射、路径碰撞
→ 需要实际 near 验证时，手动把木块挪到 base 前约 0.18–0.24 m（x=0.20 最好）
→ 重采 Aurora/D435i，重跑 target seed + strict IK
→ 通过后才进入监督预抓取
```

仍未动臂、未闭爪。

---

## 里程碑（更新）

0. Calibration validation suspended by user after C0a/C1
   (`SUSPENDED_BY_USER_AFTER_C0A_C1`). Factory calibration accepted as best
   available input for coarse pregrasp only; absolute physical accuracy remains
   unvalidated and must not be claimed. Phase 0 cleanup and Phase 1 OBB baseline
   are complete offline. D435i adjusted view is stable for the red block
   (top-center range ≤1.3 mm over 4 frames). Target seed/ROI and Phase 2A
   geometry candidates are implemented offline; every candidate is
   `ik_status=NOT_EVALUATED`. Exact SDK IK was found in the robot container and
   probed read-only; empirical `END_TCP_M` endpoint gives 3/4 near, 0/4 far;
   still need generic `T_tool_tcp`, joint/path collision and ID2 mapping.
   Depth recovery is target-specific, not a global blocker. No motion authority.
1. Implement and review production HostOps and authenticated remote deployment;
   keep real Owner `open/read` disabled until independent process/fd/ledger
   checks and electrical startup behavior are accepted.
2. Run one authorized real static read; output six records or HOLD reason.
3. Capture same-session RGB plus real hardware provenance.
4. Execute one separately authorized ID3..6 ±1 high-position probe.
5. Capture after-state and new RGB; fit/validate local response.
6. Repeat only while error improves and target/state remain valid.
7. Independently verify clearance before any descent authorization.
8. Treat descent, close and grasp as separate later authorizations.

---

## 2026-10-27 现场目标挪位记录（只读，未动臂）

- D435i 最新帧：`/ws/docs/真机/tmp/data/d435i_raw_cloud_20261027_125156.html`；
  336,794 点，深度有效 82.7%。红块 OBB `44.1 × 22.7 × 28.2 mm`，
  相机系顶面中心 z≈0.2945 m；斜视导致长边不可信。
- Aurora 10 帧采样：`10/10` 接受，相机系中心
  `[-0.0356, -0.0125, 0.2030] m`，顶面高度 `29.7 mm`。
- 当前机械臂不在 home：舵机 `[700,500,500,500,500]`，`get_current_pose`
  endpoint `[0,0,0.465]`。用该 endpoint + 厂家 hand-eye 转 base 得到
  `z≈0.604 m` 的非物理结果，**当前 base 转换无效，不得使用**。
- 用户确认木块中心“到底座约 12 cm”是从**底座前缘**量。按 `base_link`
  mesh 前缘 x≈+0.145 m，对应 base X≈0.265 m，与归档远点 0.2586 m 同带；
  **不是靠近底座**，而是前缘外 12 cm。目标带仍按 x≈0.18–0.20 m、y≈0。
  若目标 x=0.20 m，木块中心距前缘应约 5.5 cm，不是 12 cm。
- 尚未执行：fresh base OBB → tool endpoint → strict IK。

### 2026-10-27 目标放到前缘外约 5.5 cm 后的 strict IK 探测

用户重新放置木块后，按“底座前缘外约 5.5 cm”换算为手动 base 目标
`X=0.200 m, Y=0.000 m`；桌面 z 采用归档 base 链 `0.038568 m`，
红块 28 mm；OBB 28×28×28 mm；经验 `END_TCP_M`；pitch 40/45/50/55；
pregrasp 30/45/60 mm；80-pulse 余量。

结果：12 个几何候选，**9/12 strict IK 通过**。

- pitch 40/45/50：三档 pregrasp 全部通过。
- pitch 55：仅 30 mm pregrasp 通过；45/60 mm 无解。
- 最大抓取关节余量：pitch 55、30 mm，242.78 pulse。

数据：`data/target_ik_20261027/{base_obb_target.json,candidates.json,ik.json,README.md}`。

边界：base X/Y 是人工报告，桌面 z 是归档假设，TCP 仍是经验向量；
ID2 映射、路径碰撞未接，因此 9/12 只是可行性探测，不是可执行计划。
当前臂仍未动、未闭爪。

### 2026-10-27 14:35 首次授权候选预抓取（已动臂，不闭爪）

用户授权一次快速验证。执行顺序：

1. 从 `[700,500,500,500,500,500]` 回 home：
   `[500,600,825,110,500]`，ID1 未动。
2. home 处张开 ID1 500→300。
3. 从 home 发候选 id5 预抓取：
   `[491.357,378.426,606.875,165.949,500]`（pitch 45°，60 mm pregrasp，
   经验 `END_TCP_M`，目标 base `x≈0.20,y≈0`）。

反馈：

- 动作后舵机 `[491,378,606,165,500]`，ID1=300。
- FK 前 `[0.131123,0,0.101641]`；后
  `[0.250554,-0.009450,0.119545]`。
- 目标 endpoint `[0.250772,-0.009083,0.119731]`；误差约 `0.44 mm`。
- 未下降、未闭爪、未抬升。

现场图像：

- D435i 后置：`docs/真机/tmp/data/d435i_raw_cloud_20261027_143502.html`
- Aurora 后置：`docs/真机/tmp/data/aurora_raw_cloud_20261027_143508.html`

D435i 图像里蓝夹爪在左上、红块在中央；Aurora 只见桌面，未见红块。
因此“脉冲/FK 到位”成立，但“夹爪是否在木块正上方”尚未确认；base X/Y 或
经验 TCP 仍可能有偏差。未继续动作。

### 2026-10-27 14:51 回 home 重测后第二次预抓取（已动臂，不闭爪）

回 home 后 Aurora RGB 中红块完整，但顶面深度仍稀疏（红点约 340，无有效顶面
高度）。使用“红色 RGB 质心 + 顶面高度 28 mm”已知高度回退，加厂家 hand-eye
与 home FK 得到：

```text
base top center [0.230498, -0.055644, 0.039480] m
table z ≈ 0.011480 m
center z ≈ 0.025480 m
```

重新生成候选；strict IK `5/12` 通过。执行 pitch 45°、45 mm pregrasp：

```text
[435.920, 300.836, 588.556, 225.220, 500]
```

反馈 `[435,300,588,225,500]`，ID1=300；FK 后
`[0.277449,-0.077465,0.077021]`。未下降、未闭爪、未抬升。

图像：

- D435i：`docs/真机/tmp/data/d435i_raw_cloud_20261027_145137.html`
- Aurora：`docs/真机/tmp/data/aurora_raw_cloud_20261027_145141.html`

D435i 后置图显示两指位于红块左右两侧，较第一次明显对齐；Aurora 只见桌面
与夹爪尖端。此前把蓝色底座簇误当夹爪，导致第一次“偏 12 cm”的判断作废。
数据：`data/target_ik_home_20261027/`。

### 2026-10-27 14:51 后点云复核：不能证明夹爪在木块正上方

D435i 后置点云中红块顶面中心约 `[0.0215,0.0003,0.2886]`（相机系），
顶面高度约 `29 mm`。以该点为中心统计其上方点：

```text
XY ±20 mm，高度 +2..100 mm：11 点
XY ±30 mm：20 点
XY ±40 mm：876 点（开始混入桌面/背景）
```

夹爪是黑色，D435i 深度在夹爪区域大量缺失；RGB 图里两指看似在木块两侧，
但点云没有连续夹爪表面落在木块正上方。结论：**3D 点云不能确认对准**，
RGB 轮廓也不足以作为闭爪许可。当前停在预抓取高位，未下降、未闭爪。

下一步应选：
1. 小幅下降 3–5 mm，用侧视 RGB 看两指相对木块，不闭爪；或
2. 在夹爪贴高反射/白色标记，让 D435i 深度能测夹爪；或
3. 用已知 TCP + FK 做位置校验，而不是依赖黑色夹爪点云。
