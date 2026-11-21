# diffusion_grasp — 项目索引（2026-11-21）

目标：在 SLA / π0.5 之上用自采真机数据后训练，实现 5 自由度 ArmPi 的精准抓取。
动作空间是 6 个舵机脉冲（ID2–ID6 + 夹爪 ID1），`cam_high` 用 D435i 第三人称视角。

## 现状一句话

**能抓了**：红木块 14/14、绿木块 8/8（2026-11-19），远处摆位也过。
剩下的问题不在“抓不抓得到”，在**闭爪高度差 8–15 mm**（偶尔夹边、偶尔蹭桌）。

## 关键数字（2026-11-21）

| 项 | 值 |
|---|---|
| 训练集 | **577 集 / 8724 转移**，16 个物体 |
| 红木块 / 绿木块 / 蓝长方体 / 红圆柱 | 135 / 53 / 49 / 44 集 |
| 双视角（腕部 + D435i）完整的集 | 165 / 577 |
| 生产模型 | `ours6/24999`（ours5 起 5k 步增量，共 20k） |
| 离线评测集 | `data/eval_episodes` **51 集**（真机成功轨迹，不含训练数据） |
| 离线基线（ours6 / 51 集） | per-step ID4 11.6 / ID5 13.2；net ID4 38 / ID5 62 |
| 真机（2026-11-19） | 红木块 10/10、绿木块 3/3 |
| 闭爪指尖 z | 10–43 mm（示范 16–43，中位 31.6） |

## 现在能做什么

```bash
# 服务
./scripts/serve_ours4.sh ours6/24999      # 起模型（自动停旧、开隧道、自检）

# 摆位（腕部相机坐标，带机器人左右/远近提示）
python3 scripts/where_am_i.py --object red_block_30mm --target 343,125

# 真机评测
FIX=none ./scripts/validate_round.sh red_block_30mm 3

# 出对比表
python3 scripts/eval_round_report.py --since 20261121 --write
```

## 文档怎么读

| 先读 | 内容 |
|---|---|
| `plan/real_eval_quickref.md` | **命令速查 + 谁决定什么（模型 vs 脚本 vs 保护开关）** |
| `plan/eval_protocol.md` | 固定摆位九宫格、判据、三套评测集（离线 51 / 真机 6 / 真机 12） |
| `plan/20261121_bug_audit.md` | 2026-11-21 全盘检查：修的 13 个 bug + 7 个已知风险 |
| `plan/20261121_eval_set_audit.md` | 评测集泄漏事件与干净基线 |
| `plan/20261121_status.md` | **当前状态、能力边界、下一步**（取代 11-19 交接文档） |

历史（按时间，不用全读）：

```text
plan/20261117_results.md       红木块 17/18、CHUNK=2、k-NN 提示
plan/20261118_green_data_ours5.md   绿木块补数据 + ours5
plan/20261118_far_red_block.md      远处补数据 + 闭爪执行修复
plan/20261119_handoff.md            11-19 交接（已过时，留档）
plan/20261114_plan.md               第三视角主线决策
```

## 目录

```
scripts/
  run_v2.py              真机执行：远端推理、DAgger、闭爪探测、空夹重试、放回
  validate_round.sh      固定批次验证（模型版本/相机/自检/汇总）
  where_am_i.py          摆位测量（腕部相机，带机器人方向提示）
  coverage_report.py     采集覆盖九宫格
  eval_round_report.py   真机批次汇总成表
  promote_run.py         成功 run → 离线评测集（拒绝训练集泄漏）
  build_dataset.py       data/collect → data/episodes
  backfill_uv.py         用颜色检测回填历史 u/v
  fit_close_toolpoint.py 每物体 (u,v) → 工具点拟合
  build_close_hints.py   每物体闭爪位形参考表
  tunnel.sh [--watch]    云端推理隧道（--watch 自愈）
sla_integration/
  train_ours.py          π0.5 配置（LoRA，6 维单臂）
  single_arm_policy.py   输入/输出变换（cam_high = D435i）
  eval_ours.py           离线评测（teacher forcing）
  to_lerobot.py（scripts）训练集 → LeRobot v2.1
```

## 边界（已知）

- 精度上限约 1 cm：舵机死区 12–15 pulse、分辨率 5–10 mm
- FK 指尖高度有 ±10 mm 系统误差（桌面三点标定当年差 22–29 mm）
- 转角摆放（边与轴不平行 >20°）不可靠：30 mm 方块对角 42 mm，开口余量仅 3 mm
- 训练 / 离线评测 / 推理共用一张 5090，同时跑会 OOM
