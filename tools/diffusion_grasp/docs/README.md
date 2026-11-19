# diffusion_grasp — 项目索引（2026-11-10）

目标：在 SLA / π0.5 的基础上，用本项目自采的真机数据做后训练，实现**精准抓取**（当前 5 自由度 ArmPi、腕部单目、舵机脉冲动作空间）。

## 现状一句话

模型能“看见”物体（横向误差 5 pulse，BC 是 30），但**手臂姿态会推歪**：数据只教过“先伸臂再压腕”，一旦摆位超出覆盖，模型会先压腕、手臂还收着，夹爪扫到桌面。自主成功率目前接近 0；带人工纠正的采集中 8 次有 6 次抓到。

## 关键数字

| 项 | 值 |
|---|---|
| 训练集 | **381 集 / 6052 转移**，15 个物体 |
| 小橘子 `little_orange_45mm` | 42 集（36 人工 + 6 纠错） |
| 模型 | SLA（π0.5 3B + LoRA），10k 步，checkpoint `ours2/9999` |
| 离线 holdout 33 集 | ID1 28.4 / ID4 17.9 / ID5 15.6 / ID6 **5.9** pulse（BC: 51.2 / 26.8 / 33.7 / 30.3） |
| 小橘子 in-sample | net ID5 68.4、net ID1 105.6（BC 时代 140 / 201） |
| 真机自主成功 | 红木块 1 次（旧模型）；小橘子 0 次 |
| 带人工纠正 | 2026-11-10 八次运行 6 次成功，每次人工介入 2–10 步 |

## 目录与文档

```
scripts/
  run_v2.py              真机执行（--policy remote 云端推理、--dagger 接管纠错、--place-back 放回回 HOME）
  collect_one.py         一条命令采集：摆位自检 → 采一集 → 判定 → 覆盖率
  precheck_placement.py  采集前看摆位/覆盖率
  check_collect_spec.py  采集后逐集 PASS/FAIL + 覆盖网格
  compare_runs.py        真机运行统计
  build_dataset.py       data/collect → data/episodes（训练集）
  tunnel.sh              云端推理隧道
docs/
  README.md              本索引
  多物体采集命令.md        各物体的采集命令、采集前自检、collect_one 用法
  collect_spec_20261109.md 采集合格标准与失败处理
  data_collection_guide.md 采集工具全量说明（专家自动 / 人工 / place.py / 旧 DAgger）
  plan/roadmap_20261110.md 进度分析与路线（**先读这个**）
  plan/sla_deploy_20261108.md SLA 部署与踩坑记录（环境、补丁、服务、真机接入）
  SLA.md                 论文与权重链接
  archive/               过时文档
sla_integration/
  train_ours.py          π0.5 配置（6 维单臂，LoRA）
  single_arm_policy.py   输入/输出变换
  eval_ours.py           离线评估（holdout / 指定物体）
  to_lerobot.py（scripts） 训练集 → LeRobot v2.1
```

## 一条命令跑起来

```bash
# 1) 云端策略服务（AutoDL，见 plan/sla_deploy_20261108.md）
# 2) 隧道
./scripts/tunnel.sh
# 3) 真机（带纠错采集）
python3 scripts/run_v2.py --policy remote --steps 30 --skip-detect \
    --dagger --object little_orange_45mm
# 4) 采完重建
python3 scripts/build_dataset.py
```

## 真机评测

命令速查：[plan/real_eval_quickref.md](plan/real_eval_quickref.md)

## 状态（2026-11-18）

| 物体 | 集数 | 真机成功率 | 备注 |
|---|---|---|---|
| 红木块 30 mm | 111 | 17/18（94%） | 回归基线，每轮跑 5–10 集 |
| 蓝长方体 30 mm | 49 | 4/4 正对 | 转角摆放失败（对角 42 mm，开口余量仅 3 mm） |
| 红圆柱 30 mm | 44 | 4/5 | 一次冲过头 2.5–3.5 cm，已加「往回收」重试 |
| 绿木块 30 mm | 53 | 待测 | 2026-11-18 从 35 集补到 53 集，ours5 待验 |
| 笔 10 mm | 35 | 0/3 | 太细，暂不作为目标 |

训练集 562 集 / 8531 转移；每集 7–9 步（`CHUNK=2`）。精度约 1 cm，
受舵机死区（12–15 pulse）与分辨率（5–10 mm）限制，不再压。

## 状态与边界

- 云端 5090 常开（推理服务 24.6 GB）；模型 3B，本机 CPU 跑不动，**推理必须在云端**。
  训练期间必须停 serve（两者同时跑会 OOM）。
- 训练/推理链路已验证；蒸馏回小模型是后续部署选项，未开始。
- 真机动作由人监督，脚本不加额外安全限制（ID5 只受舵机包络 135–875 约束）。
