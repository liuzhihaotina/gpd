# pure_vision_grasp

纯视觉抓取工作区（A/B 两轨）。替代“点云 + D435i 外参”的路线在这里落地。

- 方案文档：`docs/pure_vision_rl_feasibility_20261027.md`
- 现状：只有 **A0（离线雅可比拟合）** 完成；其余任务见文档 §5。
- 边界：本目录全部为离线代码。不连 ROS、不发 `/servo_controller`、不读写机械臂。
  任何真机动作仍走 `arm_visual_servo_external/src/command/` 的既有入口。

## 结构

```text
docs/                         方案与调研（agent 与人都可读）
src/pure_vision_grasp/
  move_dataset.py             只读解析 visual_move_* 归档 → Sample
  jacobian_fit.py             A0：常量 / 尺度 / 位形三种图像雅可比模型 + 留出验证
tests/                        单元测试（合成数据，不依赖机器人）
scripts/run_a0.sh             跑测试 + 重算报告
data/a0_jacobian_fit_20261027/  报告（report.md 自动生成，findings.md 人工解读）
```

## 运行

```bash
scripts/run_a0.sh
```

等价于：

```bash
PYTHONPATH=src python3 -m unittest discover -s tests -q
PYTHONPATH=src python3 -m pure_vision_grasp.jacobian_fit \
  --data-root /ws/tools/arm_visual_servo_external/data/tmp \
  --out-dir data/a0_jacobian_fit_20261027
```

日志落 `log/`（以时间戳命名），不进版本库。

## 数据来源

只读 `/ws/tools/arm_visual_servo_external/data/tmp/visual_move_*`：每条含
`before/after` 的 RGB 与红块检测结果、`arm_hardware_before/after` 六轴硬件值、
`move.json` 指令。**这些是证据目录，不是训练 episode**；episode logger 仍是 A5 待办。

## A0 结论（一句话）

现役 `resident_servo_core.DEFAULT_JACOBIAN` 在这批数据上不成立（ID6 u 残差 27.9 px
vs 重拟 0.4 px）；位形条件化 J 在 n=5~8 下不可辨识；需 A1 采集才能定尺度/幅度模型。
详见 `data/a0_jacobian_fit_20261027/findings.md`。

## 下一步（需决策/授权）

| 任务 | 需要 |
|---|---|
| A1 探针采集 | 真机动作授权；3 位形格 × 2 距离格 × 4 轴 × ±2 档 × 2 重复 ≈ 192 条 ≈ 1.1 h |
| A2 在线雅可比 | 离线可写；上线改 `resident_servo_core` 前需回放验证 |
| A5 episode logger | 无授权要求，纯本地 |
| A6 舵机全状态只读 | 一次只读，确认是否有负载/温度字段 |
