# pure_vision_grasp

纯视觉抓取工作区（A/B 两轨）。替代“点云 + D435i 外参”的路线在这里落地。

- 方案文档：`docs/pure_vision_rl_feasibility_20261027.md`
- 现状：只有 **A0（离线雅可比拟合）** 完成；其余任务见文档 §5。
- 边界：本目录全部为离线代码。不连 ROS、不发 `/servo_controller`、不读写机械臂。
  任何真机动作仍走 `arm_visual_servo_external/src/command/` 的既有入口。

## 结构

```text
docs/                         方案与调研
  pure_vision_rl_feasibility_20261027.md   A/B 两轨总体方案
  a6_servo_full_state_readonly_spec_20261027.md  舵机全状态只读规格（阻塞说明）
src/pure_vision_grasp/
  move_dataset.py             只读解析 visual_move_* 归档 → Sample
  jacobian_fit.py             A0：常量 / 尺度 / 位形模型 + 留出验证
  evaluate.py                 A0b：多轴留出验证（未参与拟合的真实动作）
  jacobian.py                 A2：控制器侧雅可比（深度缩放 / Broyden / 更新门禁 / 脉冲量化）
  geometry.py                 A3：像素 ↔ 射线 ↔ 桌面平面（无点云尺度来源）
  episode.py                  A5：转发到 human_direct/episode_log.py
  replay_servo.py             A2：用归档动作回放新控制器（方向/幅度/图像位移）
tests/                        32 个单元测试，合成数据，不依赖机器人
scripts/run_all_offline.sh    测试 + A0 + A0b，日志落 log/
data/a0_jacobian_fit_20261027/          单轴拟合报告
  data/a0b_multiaxis_validation_20261027/  多轴留出报告
```

## 运行

```bash
scripts/run_all_offline.sh
```

日志落 `log/`（时间戳命名），不进版本库。

## 已完成（均无需真机授权）

| 任务 | 产出 | 结论 |
|---|---|---|
| A0 | `jacobian_fit.py` + 报告 | 现役 J 不成立；位形模型不可辨识 |
| A0b | `evaluate.py` + 多轴留出报告 | 重拟矩阵 9.14 px vs 现役 15.85 px RMS |
| A2 | `jacobian.py` + `replay_servo.py` | DLS/Broyden/门禁/量化；回放 28/29 方向一致、反演残差 4.76 px |
| A3 | `geometry.py` | 射线-平面链路 + 像素↔米标度；尺度来源定为已知块高，尚未接进规划 |
| A5 | `episode.py` → `human_direct/episode_log.py` | 指令与回读分开记录，卡住即接触可直接判；已接进 `dual_camera_grasp --episode-dir` |
| 接入 | `resident_servo_core.py` / `dual_camera_grasp.py` | 新矩阵 + Broyden 门禁 + `control_features=('u','v')` + 步长由 J 算 |
| A6 | 规格文档 | **阻塞**：需打开 `/dev/rrc`，属控制面，不属免授权 |

## 数据来源

只读 `/ws/tools/arm_visual_servo_external/data/tmp/visual_move_*`：每条含
`before/after` 的 RGB 与红块检测结果、`arm_hardware_before/after` 六轴硬件值、
`move.json` 指令。**这些是证据目录，不是训练 episode**。

## A0 / A0b 结论（一句话）

现役 `resident_servo_core.DEFAULT_JACOBIAN` 不成立（单轴 ID6 u 残差 27.9 px
vs 重拟 0.4 px；多轴留出 15.85 vs 9.14 px RMS）；位形条件化 J 在 n=5~8 下
不可辨识；重拟常量矩阵仍有 9 px 级误差，**需在线 Broyden 与 A1 采集**。
详见 `data/a0_jacobian_fit_20261027/findings.md`。

## 下一步

| 任务 | 需要 |
|---|---|
| A1 探针采集 | 真机动作授权；3 位形格 × 2 距离格 × 4 轴 × ±2 档 × 2 重复 ≈ 192 条 ≈ 1.1 h |
| A2/A4/A5 上线验证 | **代码已接**，未上真机；回放见 `data/a2_replay_20261027/findings.md` |
| A3 接入 | 尺度来源已定 `PLANE_KNOWN_HEIGHT`（已知块高），几何模块待接进规划 |
| A6 | 需停机窗口与 Owner 交接，暂缓 |
