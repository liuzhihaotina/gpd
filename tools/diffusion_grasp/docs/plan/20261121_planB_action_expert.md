# B' 方案详解：VLM 冻结 + action expert 全参（2026-11-21）

## 一、一句话

把 action expert（311M）从 **LoRA 微调**改成**全参数微调**，VLM（PaliGemma 2B）保持 LoRA/冻结。
依据是外部真机对照实验：LoRA 4/110 成功，action-expert 全参 130/200。

## 二、模型在训什么

```text
π0.5 共 3.1B
├── VLM（2B）：SigLIP 视觉 400M + Gemma 2B 语言
│     输入图像与文本 → 视觉-语言特征
└── action expert（Gemma 300M / 311M）
      读特征 + 关节状态 → flow matching 生成 50 步动作
```

三种训练强度：

| 方案 | VLM | action expert | 可训练参数 | 我们 32 GB |
|---|---|---|---|---|
| 现在 | LoRA r16 | LoRA r32 | ~40M | ✅ 实测 24.6 GB |
| **B'** | LoRA r16 | **全参 311M** | ~350M | ⚠️ 估 28–29 GB |
| C | 全参 | 全参 | 3.35B | ❌ 54 GB 起 |

LoRA 的意思是：原权重不动，每层旁挂两个小矩阵 A（in×r）、B（r×out），只更新它们；
推理时等效权重 = w + (A@B)·α/r（`openpi/models/lora.py:60-70`）。
r 只有 16/32，能表达的变化很有限。

## 三、为什么是 B'

### 3.1 外部证据

**arXiv 2610.37170**（SO-101 真机，1340 次评测，同一任务同一配方）：

```text
LoRA                    4 / 110   （3.6%）
action expert 全参     130 / 200   （65%）
```

**Dream Machines**（真机工业任务）：

```text
LoRA rank 256 比全参低 23 个百分点；rank 64 低 30–40 pp
全参约需 37 GB 显存
```

### 3.2 我们的症状与之一致

```text
ours1→ours6 全部是双 LoRA
补 30 集远处数据 → 只换来"不再压桌"，成功率仍在"同物体同摆位可用"
换物体、换摆位立刻崩（绿木块右列 ID4 差 12 cm，闭爪高度计划到 −15 mm）
```

补偿数据只能补“见过的格”，补不了“会不会迁移”——正是适配器容量不足的表现。

### 3.3 openpi 原生支持，只改一行

`openpi/models/pi0_config.py:79-95`：

```python
if "lora" in self.paligemma_variant:
    filters.append(gemma_params_filter)              # 冻结 VLM 主干
    if "lora" not in self.action_expert_variant:
        filters.append(nnx.Not(action_expert_params_filter))   # 放开 action expert
```

所以：

```python
MODEL = pi0_config.Pi0Config(
    pi05=True,
    paligemma_variant="gemma_2b_lora",     # 不变（VLM 仍 LoRA）
    action_expert_variant="gemma_300m",    # 由 gemma_300m_lora 改
)
```

**注意**：不能设 `paligemma_variant="gemma_2b"`（无 lora）——那样 freeze filter 只冻结 VLM，
但 expert 也是全参，一共 3.35B 可训练，就是 2026-11-08 那次 OOM 的原因。

## 四、起点选谁（这一步决定成败）

`train_ours.py:95` 用 `CheckpointWeightLoader("/root/autodl-tmp/sla/checkpoints/SLA_base/params")`，
但**那个目录现在是空的**（我们的 ckpt 都是 `--resume` 起来的，没走这条加载路径）。

两个选项：

### 选项 1：从 SLA_base 起（推荐，干净）

```text
需要下载 haofuly/SLA_base（12.5 GB，HF 镜像约 2 MB/s → 1.5–2 小时）
优点：可复现、和论文口径一致（从预训练权重微调）
缺点：丢掉 ours1–6 累积的 25k 步知识，得重新训
```

### 选项 2：把 ours6 的 LoRA 合并进 base，作为起点（省下载，但要写脚本）

```text
ours6/params 里每层有 w、w_a、w_b
合并：w ← w + (A@B)·α/r，删掉 lora 键
→ 得到"全参形态"的 expert 权重，VLM 保留 LoRA
优点：继承已学行为，不用下载
缺点：需写 ~80 行脚本处理 Einsum/FeedForward 两种结构，出错难查
```

**建议先做选项 1**（可复现优先）；如果下载太慢或被墙，再转选项 2。

## 五、实测（2026-11-21 18:41，已跑通）

```text
显存峰值   30 106 MiB / 32 607 MiB（92%，正好卡在 MEM_FRACTION=0.92）
速度       1.12–1.13 s/it（和双 LoRA 一样快，没有变慢）
200 步探针 loss 0.0722 → 0.0530
无 OOM
SLA_base   12.47 GB / 201 文件，hf-mirror 下载 33 分钟
```

因此 15 000 步 ≈ **4.7 小时**；checkpoint 每个约 10 GB。

**注意**：只剩 2.5 GB 余量，训练期间绝不能同时起 serve（会立刻 OOM）。

## 五之二、显存预算

```text
权重（3.1B bf16）                          ≈ 6.2 GB
expert 梯度（311M bf16）                    ≈ 0.6 GB
expert AdamW 一阶+二阶（311M fp32 ×2）      ≈ 2.5 GB
expert fp32 主副本（若框架使用）             ≈ 1.2 GB
激活（batch 8，50 步 horizon）               ≈ 15–18 GB
────────────────────────────────────────────
合计                                         ≈ 26–29 GB / 32 GB
```

现在双 LoRA 实测 24.6 GB，所以增量约 3–4 GB。

**OOM 时的降级顺序**：

```text
1. XLA_PYTHON_CLIENT_MEM_FRACTION=0.92（默认 0.9）
2. batch_size 8 → 4（时间翻倍）
3. SLA_INIT_CPU=1（host 建模型再 device_put，省峰值）
```

## 六、训练预算

| 项 | 值 |
|---|---|
| 步数 | 15k（8724 转移 ≈ 每样本见 14 次） |
| 速度 | 1.2 s/it（LoRA 实测）→ 全参估计 1.4–1.8 s/it |
| 时间 | **6–7.5 小时**（比 LoRA 的 5 小时慢） |
| 显存峰值 | 需在 200 步时用 `nvidia-smi` 确认 |
| checkpoint | params 6.3 GB + train_state ≈ 3.6 GB ≈ **10 GB/个** |
| 磁盘 | 现有 100 GB 空闲，够 |

步数依据：Dream Machines 观察到 **30k 步后不再提升**，且我们只有 8724 转移，
15k 步 ≈ 14 个 epoch，再多会过拟合。

## 七、验收标准

### 7.1 离线（15 分钟）

```bash
# 停 serve，跑 51 集评测集
eval_ours.py --ckpt <ours7> --data eval_episodes --all
```

| 指标 | ours6 基线 | B' 期望 |
|---|---|---|
| per-step ID4 | 11.6 | ≤ 9 |
| per-step ID5 | 13.2 | ≤ 10 |
| net ID4 | 38 | ≤ 30 |
| net ID5 | 62 | ≤ 45 |

离线只作警示，不作结论（历史 4 次里 3 次不一致）。

### 7.2 真机（40 分钟）

```text
9 点固定摆位 × 1 集 = 9 集（eval_protocol.md）
或 6 点 × 2 集 = 12 集
```

**必须 ≥10 集**：同一 checkpoint 重跑 10 集差异可达 2 集（20 pp），
3 集的批次分辨不出 20 pp 的改进。

| 判据 | ours6 基线 | 通过线 |
|---|---|---|
| 成功率（12 集） | 11/12（含一次空夹） | ≥ 11/12 且无压桌 |
| 闭爪 ID1 | 508–521 | 505–525 |
| 闭爪前指尖 z | 17–43（中位 22） | 28–33 |
| 计划闭爪 z 低于示范 12 mm 的次数 | 4 次 / 1 集 | 0 |

## 八、风险清单

| 风险 | 概率 | 应对 |
|---|---|---|
| 显存不够（29→32 GB 之间） | 中 | batch 4 + MEM_FRACTION 0.92 |
| SLA_base 下载慢/被墙 | 中 | 转选项 2（合并 LoRA） |
| 30k 步后不涨，15k 不够 | 中 | 加训到 25k（+4 小时） |
| 训练变慢导致一夜跑不完 | 中 | 先跑 3k 步看 loss 与速度再决定 |
| config 与 ckpt 必须配对 | **高** | 新建 `train_ours_ft`，serve 时显式传 config，别混用 |
| 全参过拟合 577 集 | 中 | 保留 LoRA 版 ours6 做 A/B，别覆盖 |

**绝对不能做**：直接改现有 `train_ours` 配置——现网 `ours6` 服务会因参数树不匹配而无法加载。

## 九、执行清单

```bash
# 1) 新建配置（只改一行 variant + 新名字）
cp src/openpi/external_config/train_ours.py src/openpi/external_config/train_ours_ft.py
#    内部：name="train_ours_ft"，action_expert_variant="gemma_300m"

# 2) 准备起点
#    选项 1：下载 SLA_base 到 checkpoints/SLA_base（12.5 GB）
#    选项 2：跑 merge_lora.py 生成 checkpoints/ours6_full

# 3) 显存试跑（200 步）
PYTHONPATH=src SLA_STEPS=200 venv/bin/python scripts/train.py train_ours_ft --exp_name probe_ft
#    观察 nvidia-smi 峰值；OOM 则降 batch

# 4) 正式训练
PYTHONPATH=src SLA_STEPS=15000 setsid nohup venv/bin/python scripts/train.py \
    train_ours_ft --exp_name ours7 > logs/train_ours7.log 2>&1 &

# 5) 验收
serve（config=train_ours_ft）→ 真机 12 集 → eval_round_report
```

## 十、和现有工作的关系

```text
B' 只改"训练强度"，不改数据、不改推理脚本、不改设备
如果 B' 有效 → 再考虑 P1（推理端动作块混合，文献 +17 pp）
如果 B' 无效 → 说明瓶颈不在适配器容量，转几何外置（GraspNet）
```

出处见 `20261121_generalization.md` 第六节。
