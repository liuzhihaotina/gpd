# pure_vision_grasp

腕部 RGB 纯视觉抓取工作区。替代「点云 + D435i 外参」路线：用图像雅可比做像素闭环，
在线 Broyden 修正，尺度来自已知块高的桌面平面，不依赖深度/点云。

- 总体方案：`docs/pure_vision_rl_feasibility_20261027.md`（A/B 两轨，§5 任务清单）
- 边界：`src/`、`tests/`、`scripts/run_all_offline.sh` 全部离线——不连 ROS、不发
  `/servo_controller`、不读写机械臂。**唯一例外是 `scripts/a1_probe.py`，它会驱动真机。**
- 控制器侧实现在 `arm_visual_servo_external/src/human_direct/`（部署进容器的那份）；
  本目录 `jacobian.py` / `episode.py` 只是转发，保证单一事实来源。

## 结构

```text
docs/
  pure_vision_rl_feasibility_20261027.md         A/B 两轨总体方案与本机约束
  a6_servo_full_state_readonly_spec_20261027.md  舵机全状态只读规格（阻塞说明）
  resources_local_and_external_20261027.md       本机 / 机械臂 / 云 GPU + 反向隧道资源与开源实现清单
src/pure_vision_grasp/
  move_dataset.py   只读解析 visual_move_* 归档 → Sample(pose, dq, du, dv, ds)，拒收计数
  jacobian_fit.py   A0：常量 / 尺度 / 位形三种模型 + k-means 留簇交叉验证
  evaluate.py       A0b：多轴留出验证（未参与拟合的真实组合动作）
  jacobian.py       A2：转发 human_direct/servo_jacobian.py（DLS / 深度缩放 / Broyden / 门禁 / 量化）
  geometry.py       A3：像素 → 射线 → 平面 z=h → base XY；像素/米局部标度
  episode.py        A5：转发 human_direct/episode_log.py（指令与回读分开记）
  replay_servo.py   A2：归档动作回放新控制器，查方向 / 幅度 / 图像位移
tests/
  test_jacobian_fit.py   拟合、尺度、位形、交叉验证、k-means、加载器
  test_servo_modules.py  量化、雅可比、几何、episode
scripts/
  run_all_offline.sh     测试 + A0 + A0b + A2 回放，日志落 log/
  a1_probe.py            A1 真机单轴探针扫动（需动作授权）
data/
  a0_jacobian_fit_20261027/            单轴拟合 report.md/json + findings.md
  a0b_multiaxis_validation_20261027/   多轴留出 report
  a2_replay_20261027/                  回放 report.json + 接入记录 findings.md
  a1_probe_20261027/                   A1 run.jsonl + stats.json（未入库）
```

## 运行

离线（无需授权）：

```bash
scripts/run_all_offline.sh
```

数据根默认 `/ws/tools/arm_visual_servo_external/data/tmp`，可用 `DATA_ROOT=` 覆盖。
日志 `log/offline_<时间戳>.log`，不进版本库。共 33 个单元测试，合成数据，不依赖机器人。

A1 真机探针（**会动机械臂，需授权与人在场**）：

```bash
python3 scripts/a1_probe.py --plan                 # 只打印计划，不动
python3 scripts/a1_probe.py --execute --yes        # 执行
python3 scripts/a1_probe.py --execute --yes --max-probes 8
touch /tmp/a1_stop                                 # 当前探针做完后停（Ctrl-C 同效）
```

A1 计划：ID3–ID6 × ±10/±30 × 2 距离格（D0 名义 / D1 = ID5 −20）= 32 探针、34 次动作，
按 28 s/次估 ≈ 16 min。安全约束：只动 ID3–6、|delta| ≤ 30、不碰 ID1 夹爪与 ID2；
正负成对；每步先确认红块可见，丢失即跳过；每 8 步与结束时绝对回起点（限幅 40）。
每次动作经 `capture_around_move.py` 归档为 `visual_move_*`，与 A0 读的格式一致。

## 进度

| 任务 | 产出 | 状态 / 结论 |
|---|---|---|
| A0 | `jacobian_fit.py` + 报告 | 现役 J 不成立；位形模型在 n=5~8 下不可辨识 |
| A0b | `evaluate.py` + 多轴留出报告 | 重拟 9.14 px vs 现役 15.85 px RMS（5 条多轴） |
| A2 | `servo_jacobian.py` + `replay_servo.py` | 代码已接；回放 28/29 方向一致、反演残差 4.76 px |
| A3 | `geometry.py` | 射线-平面链路已测；尺度来源定 `PLANE_KNOWN_HEIGHT`，未接进规划 |
| A4 | `dual_camera_grasp.py` | ±20 固定步长改为由 J 列计算 |
| A5 | `episode_log.py`，`dual_camera_grasp --episode-dir` | 已接，默认关闭 |
| A1 | `scripts/a1_probe.py` | 2026-10-27 22:44 首跑 4 探针全成功；22:47 起全量运行中 |
| A6 | 规格文档 | **阻塞**：需打开 `/dev/rrc`，属控制面变更 |

A2/A4/A5 改动**未上真机验证**。

## 关键结论

### A0：现役 `DEFAULT_JACOBIAN` 不成立

数据：134 个 `visual_move_*` 目录，66 条可用 commanded；24 条单轴样本。

| 轴 | 特征 | 现役 J | 重拟 J | 现役残差 RMS | 重拟残差 RMS（in-sample） | 重拟 LOO |
|---|---|---:|---:|---:|---:|---:|
| ID6 | u | +2.980 | +1.558 | 27.86 px | 0.43 px | 0.59 px |
| ID5 | v | +2.030 | +1.040 | 18.85 px | 3.35 px | 3.61 px |
| ID4 | v | −3.600 | −2.452 | 15.86 px | 6.59 px | 9.79 px |
| ID3 | v | +2.830 | +2.277 | 13.92 px | 7.87 px | 9.76 px |

ID6：按现役 2.98 px/pulse 发 28 pulse，期望 83 px、实测 44 px，单步差 39 px——
「像素收敛、实物差 5 cm」的定量来源。

- 尺度模型（J ∝ s）只在 ID3/ID4 上 LOO 变好，ID5/ID6 变差；距离效应与脉冲幅度非线性在现数据中混淆。
- 位形条件化模型留簇残差 10–1500 px，全部标 `POSE_MODEL_UNDERDETERMINED` / `INSUFFICIENT_SAMPLES`。
- 76 条 commanded 中 10 条动作前/后无红块（13% 检测丢失），与深度无关。

### A0b：多轴留出

| 矩阵 | 深度缩放 | RMS | 最大误差 |
|---|---|---:|---:|
| 重拟 | 否 | 9.14 px | 17.56 px |
| 重拟 | 是 | 9.54 px | 19.46 px |
| 现役 | 否 | 15.85 px | 28.56 px |
| 现役 | 是 | 13.28 px | 27.21 px |

重拟好 42%，但 50–90 px 动作仍有约 9 px 误差 → 常量矩阵不够，需在线 Broyden + A1 采集。

### A2：接入与回放

- `DEFAULT_JACOBIAN` 换为 A0 重拟值，旧值保留为 `LEGACY_JACOBIAN`。
- `broyden_update_gated` 拒绝四类更新：脉冲低于死区（< 8）、图像位移不可分辨（< 2 px）、
  预测与实测相差超 3 倍、非有限值；拒绝原因写入 `broyden_reason`。
- `control_features=('u','v')`：`s` 照算照报但不驱动关节。原因：重拟后 ds/pulse 仅 0.24–0.42 px，
  联立 (u,v,s) 需 600+ 脉冲，远超 `max_excursion=80`；且 ds 估计噪声 6–8 px 大于 3 px 容差。
  距离由 `dual_camera_grasp` 外层循环控制。
- 回放 29 条（含 5 条多轴）：方向一致 28/29；gain=1 无阻尼反演残差 RMS 4.76 px、中位相对误差 4.2%；
  出厂设置（gain=0.6, damping=0.1）RMS 15.4 px，属有意欠步。

## 数据来源

只读 `/ws/tools/arm_visual_servo_external/data/tmp/visual_move_*`：每条含 before/after RGB 与红块检测、
`arm_hardware_before/after` 六轴硬件值、`move.json` 指令与闭环状态。
**这些是证据目录，不是训练 episode。**

## 已知缺口

- `s0`（sqrt 红块像素数）是否等价真实距离未验证，受姿态倾斜影响。
- 红块触边 / 遮挡未区分（`DETECTED_PROXY_ONLY` 不分）。
- before/after 帧与动作完成的时间对齐未量化。
- ID3 大脉冲增益降约 30%，成因（死区 / 回差 / 距离）待 A1 正交采样分开。
- 重拟 J 适用域：`s0 ∈ [64,148]`，位形见 `data/a0_jacobian_fit_20261027/report.json` 的 `pose_normalisation`。

## 下一步

| 任务 | 需要 |
|---|---|
| A1 完成后重跑 A0/A0b | 把 A1 归档并入拟合，看 LOO 是否下降 ≥ 30% |
| A2/A4/A5 上真机 | 授权；顺序：`--episode-dir` dry-run → ±10 单轴 3 次查 `broyden_reason` → 完整 `dual_camera_grasp` |
| A3 接入 | 几何模块接进规划 |
| A6 | 停机窗口与 Owner 交接，暂缓；先用「指令-回读差」作接触信号 |

验收 gate（方案 §5）：留一残差 RMS 降 ≥ 30%；15 步内 ≤ 8 px；静止重观测 XY std ≤ 3 mm；
连续 10 次抓取成功率提升且零越界。
