# 端侧小策略蒸馏

Hailo-10H 端侧蒸馏项目的文档与交付物。

| 路径 | 内容 |
|---|---|
| `plan.md` | 整体规划（M0–M4、验收门槛、风险） |
| `thread/` | 与训练侧的往来文档（12 轮），`thread/README.md` 有轮次索引 |
| `refs/` | 外部调研与参考（机器人策略蒸馏提点实践指南等） |
| `onnx/` | v2 交付：w64/w128/w192 + norm_stats + calib_512 |
| `onnx_v3/` | v3 交付：三档 ONNX + teacher_eval116 + val674 + ref_12ch + 随机标定集 |
| `onnx_v3/hef/` | 编译产物（H10 HEF） |
| `experiments/` | 端侧实验记录 |

## 当前状态（2026-12-05）

- 定版 **w128**；BC 与 BC+KD 两版 HEF 均已编好（0.43 ms，量化误差 1.5 / 2.1 pulse）
- 安全网关落地：`safety_core.py` / `safety_ros.py` + 7 条单测，包络照抄 run_recorded_sequence.py
- analyze-noise 结论：量化不是瓶颈，维持 INT8（详见 experiments/2026-12-05_analyze_noise.md）

## 历史状态（2026-12-04）

- w192 已编成 HEF：3.0 MB，设备延迟 **0.55 ms**
- HEF vs ONNX：交付标定集 1.86 pulse；同分布标定 0.57 pulse → 待用随机标定集重编
- HEF vs teacher 13.25 pulse，vs 真值 11.60（同一批 100 行，单集样本）
- 下一步：随机标定重编 → val674 全量回放 → 接 ROS 串口
