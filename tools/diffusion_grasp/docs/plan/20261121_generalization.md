# 泛化路线：外部证据与本项目取舍（2026-11-21）

目标：自主抓取**任意物体**。本文只写有出处的结论 + 落到本项目上的代价。

## 一、先定位差距

| | 集数 | 物体数 |
|---|---|---|
| 本项目 | 577 | 16 |
| π0.5 / OpenVLA 级预训练 | 10⁵–10⁶ | 数百–数千 |

差 3 个数量级。**泛化不可能来自我们的 577 集**，只能来自「预训练权重」+「结构化先验」。

## 二、外部证据（按对本项目的价值排序）

### 2.1 LoRA 训练是主要瓶颈 — 最高优先级

**"From 12 to 200 Demonstrations"**（arXiv 2610.37170，2026-10，SO-101 真机 1340 次评测）在同一任务上比了 ACT / Diffusion Policy / SmolVLA / π0.5：

```text
π0.5 的微调配方比数据量更重要
LoRA：           4 / 110 成功        （3.6%）
action-expert 全参：130 / 200 成功   （65%）
π0.5 在 12 集时就有 16/40，25 集 28/40，之后接近 70%
```

**Dream Machines**（2026-09，德国工厂真机任务）同向结论：

```text
LoRA rank 256 比全参低 23 个百分点；rank 64 低 30-40 pp
全参需要约 37 GB 显存
训练超过 30k 步不再涨；验证集动作误差无法区分好坏 checkpoint
```

**我们现在的配方是 `gemma_2b_lora` + `gemma_300m_lora`（两侧都是 LoRA）**，
ours1→ours6 全部在这个配方下训练。这解释了为什么补 30 集只换来“不再压桌”，
而成功率一直卡在“同物体同摆位可用”。

### 2.2 推理时的动作块重规划/混合，价值等于训练

Dream Machines：仅调整**推理端如何重规划与混合动作块**，同一个 checkpoint 成功率 76% → 93%；
另一个 90% → 98%。比换数据便宜得多。

我们已经在摸索：`--chunk 2`、`--close-lookahead 6`、计划路径。但都是手调的，
且**没有做时间上的混合**（重叠多帧预测加权）。这是一个高性价比缺口。

### 2.3 场景多样性 > 数据量

Dream Machines：同样采集时间下，**5 个场景 vs 1 个场景，成功率 +30 pp**。
我们是反的：红木块一个物体占 126 集（22%），背景几乎不变。

### 2.4 人工纠正数据是最便宜的提升

同一篇：**240 次带人工纠正的 rollout** 把 1 小时数据的策略从 28% → 88%，
1.7 小时训练数据就打过了 21 小时的模型。

我们的 DAgger 采集就是这个形态，但**纠正只针对摆位，没有针对“闭爪高度”做专门纠正**。

### 2.5 泛化到新物体：几何外置是主流

- GraspNet-1Billion（CVPR 2020）：97,280 帧、用 **RealSense D435**（我们的同款）采集、
  190 个杂乱场景；权重公开（graspnet/graspnet-baseline）。
- Contact-GraspNet（ICRA 2021）：点云 → 6-DoF 抓取分布，NVlabs 开源。
- 2025-2026 仍在沿这条线（GtG 2.0, arXiv 2505.02664；bin-picking 端到端 6-DoF, 2405.06336）。

**共同点：抓取位姿由「物体表面几何」给出，不靠学习“这个物体该闭多高”。**
我们的痛点（闭爪高度差 20-40 mm）在这条线下自然消失——高度就是接触点的高度。

### 2.6 评测噪声比想象的大

- 12→200 那篇：同一 checkpoint 跑两次，10 集里差 2 集（20 pp）。
- Dream Machines：40 次 rollout 的 95% 置信区间约 ±15 pp。

**我们现在每批 3 集，分辨率约 ±30 pp**，只能发现“完全坏掉”，不能比较小改动。

## 三、落到本项目的四条行动（按性价比）

### P0 换配方：VLM 冻结 + action-expert 全参（半天，最高期望值）

```text
现状  gemma_2b_lora + gemma_300m_lora      （全 LoRA）
改成  gemma_2b(冻结) + gemma_300m(全参)    （约 20-26 GB 显存，32 GB 可行）
起点  SLA_base（预训练权重），不用我们 LoRA 的 checkpoint
步数  10k，batch 8
预计  3.3 小时训练
```

依据：12→200 那篇的“action-expert 全参 130/200 vs LoRA 4/110”；LeRobot 文档也提供
“VLM frozen 省显存、略有成功率代价”的配方（全参 37 GB 我们放不下）。

验证：同一套 3 集固定摆位 × 2 轮（合计 6 集），看成功率与闭爪 ID1/z。
**注意噪声 ±20-30 pp**，所以至少要 10 集才能分辨 20 pp。

### P1 推理端动作块混合（1 天，收益可能等同训练）

```text
每次推理拿到 50 步预测；当前只执行前 1-2 步
改成：保留最近 N 次预测，对第 t 步做加权平均（时间集成）
     权重按预测年龄衰减，如 w = exp(-age/τ)
```

依据：Dream Machines 76% → 93%（仅改推理端）。

### P2 提升评测分辨率（半小时，先于任何优化）

```text
固定 9 点（eval_protocol.md），每点 2 集 → 18 集/轮
或固定 6 点 × 3 集 → 18 集
```

现在 3 集一轮的结论基本都是噪声。

### P3 新物体路线：几何外置（3-5 天，泛化的正路）

```text
D435i 深度 → GraspNet / Contact-GraspNet 预训练 → 4-DoF 顶抓位姿
→ IK（我们已有 arm_kinematics）→ 腕部伺服微调（代码已有）→ 夹
```

风险点（已知）：相机→底座标定 ±10-20 mm。对策：位姿只用于粗定位，
最后 2 cm 用腕部相机伺服（已有 `--servo`），把误差磨到 ±5 mm。

先做单物体验证：拿 GrabNet 对一个**没训过的物体**出抓取位姿，手动确认 IK 可达，再上真机。

## 四、不建议现在做

| 方向 | 理由 |
|---|---|
| 继续按物体堆数据 | 每物体 50 集 × 20 物体 = 1000 集，只能覆盖有限集合，且我们已经在“摆位覆盖”上撞墙 |
| 强化学习 | 真机采样成本高，奖励设计未解决；先用模仿学习把基础能力拉满 |
| 换更大模型 | 32 GB 卡放不下更大的 VLM；收益未知 |
| 深度定闭爪高度（B） | 已实测不可行（桌面平面估计跳动 18 mm，见 20261121_depth_height_experiment.md） |

## 五、建议的下一步（本周）

```text
1. P2 提升评测分辨率（半小时）——把 9 点固定下来
2. P0 换配方训练 ours7（3.3 小时）——当晚跑，第二天评测 10 集
3. 若 P0 有效（+15 pp 以上）：做 P1；无效：直接转 P3
```

## 六、出处

- Cowling, "From 12 to 200 Demonstrations: How ACT, Diffusion Policy, SmolVLA and π0.5 Scale on a Low-Cost Arm", arXiv 2610.37170 (2026-10)
- Dream Machines, "Empirical results fine-tuning π0.5 on a real manufacturing task" (2026-09)
- Hugging Face LeRobot, π0.5 (pi05) policy docs — 训练参数与 "VLM frozen" 配方
- Fang et al., GraspNet-1Billion, CVPR 2020；github.com/graspnet/graspnet-baseline
- Fang et al., Contact-GraspNet, ICRA 2021；github.com/NVlabs/contact_graspnet
- Grasp the Graph 2.0, arXiv 2505.02664；Efficient End-to-End 6-DoF Grasps, arXiv 2405.06336
- ControlVLA（少样本物体中心适配）：proceedings.mlr.press/v305/li25c.html
- Colosseum V2（VLA 泛化基准，显示对扰动敏感）：arXiv 2605.27759
