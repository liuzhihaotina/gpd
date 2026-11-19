# SLA 部署实施（2026-11-08）

目标：在云 GPU 上把 SLA（π0.5 + 空间对齐）跑起来，先做一次 LoRA 后训练，产出可对比的 holdout 指标，
再决定是否上真机（门限见 `sla_validation_pipeline.md`）。

## 1. 仓库与配置实况（已核对源码）

| 项 | 内容 |
|---|---|
| 代码 | `github.com/OpenHelix-Team/Spatial-Forcing` 的 `SLA/` 目录，1.7 MB 源码（734 文件） |
| 训练入口 | `scripts/train_align.py <CONFIG_NAME> --exp-name=<NAME>` |
| 归一化统计 | `scripts/compute_norm_stats.py --config-name <CONFIG_NAME>` |
| 基座权重 | HF `haofuly/SLA_base`，201 文件 / **12.47 GB**，orbax |
| 对齐教师 | `haofuly/SLA_training_component`（OmniVGGT、DINOv2） |
| 示例配置 | `src/openpi/external_config/train_real_world_handover_vegetable.py` |
| 依赖 | **jax[cuda12]==0.5.3 + flax 0.10.2**、torch 2.7.1、lerobot、transformers 4.53.2 |

示例配置的要点：

```python
model=pi0_config.Pi0Config(pi05=True)            # π0.5，3B
data=LeRobotPiperDataConfig(..., use_eef_action=False, unified_gripper=True, use_quantile_norm=True)
state_dropout_prob=0.25
align_enabled=True, vggt_weight_path="checkpoints/omnivggt", vla_layers_align=12
align_loss_coeff=0.5, use_camera_params=False
num_train_steps=20_000, batch_size=64
```

## 2. 和我们本体的三处不匹配

`PiperInputs`（`src/openpi/policies/piper_policy.py`）是**双臂 Piper**：6+1 关节 × 2 = 14 维 state/action，
三路图像（`cam_high`、`left_wrist`、`right_wrist`）。

| 项 | Piper 假设 | 我们 |
|---|---|---|
| 本体 | 双臂 6 关节 + 夹爪 | 单臂 5 关节 + 夹爪 |
| state/action 维度 | 14 | **6**（ID2..ID6 + ID1） |
| 图像 | 3 路 | 1 路腕部 640×400 |
| 动作语义 | 关节角（rad） | 舵机脉冲（300–655） |

做法：新写一个 `SingleArmInputs/Outputs`（复制 `PiperInputs`，去掉右臂分支），state/action 取 6 维；
三路图像槽位填同一帧、`image_mask` 只把 `base_0_rgb`（或 `right_wrist`）置 True。
π0.5 的 state/action 会在模型内补零到 32 维，6 维输入本身是支持的。

## 3. 数据格式（LeRobot v2）

需要的列：

```text
observation.images.right_front   (腕部帧，另两路可省略/同帧)
observation.state                float32[6]  = [ID2,ID3,ID4,ID5,ID6,ID1] 归一化后
action                           float32[6]  下一帧的同一组（脉冲增量由 DeltaActions 生成）
prompt                           字符串
```

- 归一化：脉冲 / 1000 或 (x-500)/200，保持与现有 BC 相同量纲，便于比较。
- 切分：沿用 `train 298 / val 8 / holdout 33`（按 `start_u` 的 350–450 规则），保证与 BC 可比。
- 转换脚本：`scripts/to_lerobot.py`（待写），输出 `Data/ours_lerobot/`，含 `meta/info.json`、`episodes.jsonl`、
  `data/*.parquet`、`videos/` 或 `images/`。

## 4. 环境

```bash
git clone --depth 1 https://github.com/OpenHelix-Team/Spatial-Forcing.git
cd Spatial-Forcing/SLA
GIT_LFS_SKIP_SMUDGE=1 uv sync          # 装 jax[cuda12]==0.5.3 / flax 0.10.2 / torch 2.7.1
```

权重：

```bash
hf download haofuly/SLA_base --repo-type model --local-dir checkpoints/
hf download haofuly/SLA_training_component --repo-type model --local-dir checkpoints/
```

## 5. 两个硬约束（决定用哪台机器）

### 5.1 JAX 0.5.3 与 RTX 5090

jax 0.5.3 发布于 2025 年，CUDA 12 轮子针对 sm_80/86/89/90 编译；RTX 5090 是 **sm_120（Blackwell）**，
需要 CUDA 12.8+ 与更新的 jaxlib。实测结论见第 6 节。
若要在 5090 上跑，必须升 jax（0.7.x + CUDA 12.9），但 flax 0.10.2 与 openpi 的 orbax 版本会连带升级，
属于"改依赖跑通"的工作量，不适合作为第一版部署。

**建议**：租 A100 80 GB 或 H100 80 GB（sm_80 / sm_90），jax 0.5.3 原生支持，显存也够全参。

### 5.2 磁盘

当前 AutoDL 实例：overlay 30 GB，已用 13 GB，剩 18 GB。
需要：SLA_base 12.5 GB + training_component（1–2 GB）+ venv（jax/torch/flax 约 8 GB）+ 仓库与数据 2 GB ≈ **24 GB**。
现状不够。A100/H100 实例默认数据盘 50–100 GB，直接解决。

## 6. 实测记录

（见下方"实测"小节，随验证更新）

## 7. 建议的执行顺序

1. 租 A100 80 GB（≥100 GB 数据盘）→ 装环境 → 下权重（12.5 GB，约 10 min）。
2. 写 `to_lerobot.py` + `single_arm_policy.py` + `external_config/train_ours.py`，
   先 `align_enabled=False` 跑通一次 π0.5 LoRA（纯动作学习基线）。
3. 打开 `align_enabled=True`（需要 OmniVGGT 权重；`use_camera_params=False` 可先不给标定）。
4. `compute_norm_stats.py` → `train_align.py` → holdout 指标（脉冲 MAE + 开环累计），与 BC 的 19/17 pulse 对比。
5. 过 G1 再进影子模式（见验证流水线文档）。

## 8. 成本

| 项 | 时长 | 备注 |
|---|---|---|
| 环境 + 权重 | 0.5 h | 一次性 |
| LoRA 20k step（bs 64） | 3–6 h | A100 80 GB，3B + OmniVGGT 教师 |
| 全参微调 | 8–16 h | 需要 80 GB，LoRA 不过再考虑 |
| 推理验证 | 0.5 h | 影子模式 |

---

# 实测记录（2026-11-08 19:00–20:30 CST，RTX 5090 单卡）

## 环境结论

| 项 | 结果 |
|---|---|
| JAX 0.5.3 + sm_120 | **可用**（bf16 matmul 与 grad 均跑通，非仅建出设备） |
| 磁盘 | 根分区 30 GB 太小；`/root/autodl-tmp` 独立 50 GB，权重/环境/checkpoint 全放那里 |
| 权重 | `SLA_base` 12.5 GB 下载完成（hf-mirror + `HF_HUB_DISABLE_XET=1`，约 40 min，中途多次卡死需 watchdog 重试） |
| 环境 | uv venv，jax 0.5.3 / flax 0.10.2 / torch 2.7.1+cu126 / lerobot 0.3.3 / transformers 4.53.2 |

## 必须打的补丁（否则跑不起来）

1. `lerobot.common.datasets.lerobot_dataset` → `lerobot.datasets.lerobot_dataset`
   （lerobot 0.3.x 去掉了 `common`；`src/openpi/training/data_loader.py` 与 `scripts/compute_norm_stats.py` 两处）
2. `jaxtyping==0.2.36`、`pyarrow==16.1.0`（新 pyarrow 要求 numpy≥2，与 openpi 的 numpy 1.26.4 冲突）
3. 视频解码用 `torchcodec 0.5` + 系统 ffmpeg 4.4（`apt-get install ffmpeg libavdevice58`）；
   PyAV 路线会挂在 torchvision 的 `metadata_errors` 参数上
4. **LoRA 不是默认**：`Pi0Config` 默认 `gemma_2b` / `gemma_300m`，`freeze_filter` 由默认配置生成时
   等于不过滤 → 3.35B 全参可训练，AdamW 状态 ~27 GB，32 GB 卡必 OOM。
   改成 `gemma_2b_lora` / `gemma_300m_lora`，且 `freeze_filter` 必须来自**同一个** config 对象
5. `ema_decay=None`（EMA 会再复制一份参数）
6. 32 GB 卡上 fp32 初始化（13.6 GB）+ bf16 冻结副本仍不够：`scripts/train.py` 打 `SLA_INIT_CPU=1` 分支，
   在 host 上建模型 → init 里转 bf16 → `jax.device_put` 上卡。训练可正常进行
7. checkpoint 目录软链到 `/root/autodl-tmp`（单个 checkpoint ~13 GB，根分区放不下）

## 数据与训练

| 项 | 值 |
|---|---|
| 转换 | 339 集 → LeRobot v2.1，424 MB，5311 帧 |
| 归一化统计 | `compute_norm_stats.py --config-name train_ours`，663 个 batch，写入 `assets/ours` |
| 权重加载 | `SLA_base` 成功载入 6 维单臂 config（action head 32 维补零生效），loss 0.076 |
| 速度 | **约 12 s/step**（batch 8），≈300 step/h |
| 计划 | 2000 step ≈ 6.5 h（约 3 个 epoch），`--save-interval 500`，max_to_keep=1 |

## 待办

- 2000 step LoRA（`align_enabled=False`）跑完 → 离线评估 holdout 33 集动作 MAE 与开环累计
- 再开 `align_enabled=True`（需要 OmniVGGT 4.9 GB，正在下）做 A/B
- 3B 全参不可行（AdamW 状态 27 GB + 参数），如需全参要 80 GB 卡

---

# 第一次后训练结果（2026-11-08 21:35）

`train_ours / ours1`：LoRA（`gemma_2b_lora` + `gemma_300m_lora`），2000 步，batch 8，
`align_enabled=False`，耗时 **43 分钟**（≈1.3 s/step，比首步 12 s 快得多——那 12 s 是编译）。

## 离线评估（holdout 33 集，同一套切分，脉冲单位）

| 指标 | v5 BC（44 MB） | SLA LoRA 2000 步 | 变化 |
|---|---|---|---|
| 逐帧 MAE ID1（夹爪） | 51.2 | 57.4 | 略差 |
| 逐帧 MAE ID2 | 56.1 | **15.5** | −72% |
| 逐帧 MAE ID5（深度） | 33.7 | **27.2** | −19% |
| 逐帧 MAE ID6（横向） | 30.3 | **8.6** | −72% |
| 开环 net MAE ID6 | 197.6 | **38.7** | −80% |
| 开环 net MAE ID2 | 194.9 | **65.7** | −66% |
| 开环 net MAE ID5 | 132.0 | 127.6 | 持平 |
| 开环 net MAE ID1 | 191.9 | 202.0 | 略差 |

结论：2B 级 VLA 的空间对齐能力在**横向（ID2/ID6）**上碾压 44 MB CNN，深度小胜；
夹爪闭合量没学好（和 BC 同病，且更保守）。这正好对上真机上"松松划过"的现象。

## 评估方法

`sla_integration/eval_ours.py`：用 `policy_config.create_trained_policy` 载入 checkpoint，
按 LeRobot 的 flat 列名喂单步观测，输出经 `AbsoluteActions` 还原为绝对脉冲；
同时算逐帧 MAE 与开环累计（与 BC 的 `check_new_eps.py` 同口径）。

## align 路径的三个额外坑（2026-11-08 22:00–23:10）

1. **`omnivggt` 构造 patch-embed 时调 `torch.hub.load('facebookresearch/dinov2','dinov2_vitl14_reg')`**
   （`src/omnivggt/models/aggregator.py:197`）。离线时会直接报 "no internet connection"。
   代码里留了本地分支：把 `dinov2_vitl14_reg4_pretrain.pth` 放到 `checkpoints/dinov2/` 即可，不必下整个 2.6 GB 目录。
2. **torch 必须是 cu128**：`torch 2.7.1+cu126` 在 5090（sm_120）上报
   `CUDA error: no kernel image is available`。JAX 侧没事，因为 jaxlib 走 PTX。
   装法：`--index-url https://mirrors.aliyun.com/pypi/simple/ --find-links <本地cu128轮子>`，
   轮子用 `curl -C -` + `source /etc/network_turbo` 直下（4.4 MB/s），别指望 uv 从 download.pytorch.org 拉。
3. **torch cu128 会把 numpy 顶到 2.5.4**，openpi/JAX 侧随即 segfault（core dumped）。必须装回 `numpy==1.26.4`。

跑起来后：1.8 s/step、GPU 18.7 GB、2000 步约 60 分钟。

## align A/B 结果（2026-11-09 00:12 完成）

同一批 33 集 holdout，三组只差训练配置，评估口径完全一致（脉冲单位）。

| 指标 | v5 BC | SLA LoRA 无对齐 | SLA LoRA + 对齐 | 对齐带来的变化 |
|---|---|---|---|---|
| per-step ID2 | 56.1 | 15.5 | 15.7 | 持平 |
| per-step ID5 | 33.7 | 27.2 | **26.0** | −4% |
| per-step ID6 | 30.3 | 8.6 | 8.5 | 持平 |
| per-step ID1 | 51.2 | 57.4 | 56.3 | 持平 |
| net ID2 | 194.9 | 65.7 | 63.5 | 持平 |
| net ID5 | 132.0 | 127.6 | **103.3** | **−19%** |
| net ID6 | 197.6 | 38.7 | 39.4 | 持平 |
| net ID1 | 191.9 | 202.0 | 201.4 | 持平 |

结论：
1. **主要收益来自 π0.5 预训练本身**（ID2/ID6 比 BC 好 66–80%），不是对齐损失。
2. **对齐确实改善了深度**（net ID5 127.6 → 103.3），方向与论文一致，但幅度只有一档。
3. **夹爪（ID1）三组都没解决**，比 BC 还略差。这是下一阶段的唯一硬骨头。
4. 对齐让步时从 1.3 s 涨到 1.8 s（+38%），2000 步多花 18 分钟。

代价对比：4.87 GB 教师 + 1.2 GB DINOv2 + torch 补丁链，换来 net ID5 −19%。
是否保留对齐，取决于真机上深度误差是否真的是瓶颈——目前 BC 已经在 ID5 上接近饱和（127.6 vs 132.0）。

## 待办（按优先级）

1. 夹爪：ID1 损失加权 2–3 倍，或单独输出头；否则真机仍是"夹空/滑脱"。
2. 训练步数：2000 步 ≈ 3 epoch，ID1 可能只是没训够。
3. 真机验证前必须先解决推理部署（3B 在机器人侧 CPU 跑不动，见验证流水线文档）。

## 10k 步结果（2026-11-09 10:18 完成）

同一批 33 集 holdout，四组对比（脉冲单位）：

| 指标 | v5 BC | SLA 2k | SLA 2k+对齐 | **SLA 10k** |
|---|---|---|---|---|
| per-step ID1 | 51.2 | 57.4 | 56.3 | **22.6** |
| per-step ID2 | 56.1 | 15.5 | 15.7 | **11.3** |
| per-step ID5 | 33.7 | 27.2 | 26.0 | **15.7** |
| per-step ID6 | 30.3 | 8.6 | 8.5 | **5.4** |
| net ID1 | 191.9 | 202.0 | 201.4 | **109.6** |
| net ID2 | 194.9 | 65.7 | 63.5 | **37.9** |
| net ID5 | 132.0 | 127.6 | 103.3 | **69.6** |
| net ID6 | 197.6 | 38.7 | 39.4 | **19.2** |

结论修正：
1. **2000 步时 ID1 差不是模型不会，是没训够**。10k 步 ID1 逐帧 51.2 → 22.6（比 BC 好 56%），开环 191.9 → 109.6（好 43%）。
2. 其他轴继续单调改善：ID6 净误差 197.6 → 19.2（−90%），ID2 194.9 → 37.9（−81%），ID5 132.0 → 69.6（−47%）。
3. 2k 时"对齐改善深度"的结论在 10k 下被数据量盖过：10k 无对齐的 net ID5（69.6）已经优于 2k+对齐（103.3）。对齐的边际价值需要 10k 下重测才有意义。
4. 训练时间 3h21m（1.2 s/step），两个 checkpoint 各 8.9 GB。

## 现在的真实瓶颈

ID1 仍有 ~110 pulse 的开环误差，对应真机上"夹到一半"或"夹空"。
下一步优先级：
1. 10k + align 复测对齐的边际价值（5 h，¥15）——可选，收益已难量化。
2. 真机：3B 模型需要"云上推理 + 机器人侧执行"通道，或蒸馏回 44 MB。
3. ID1 专项：2k→10k 的改善说明"数据量/步数"有效，继续加步数或给 ID1 加权都能再压。

## 真机接入（云上推理 + 本机执行，2026-11-09）

### 服务端

```bash
cd /root/sla/SLA
PYTHONPATH=src:packages/openpi-client/src /root/autodl-tmp/sla/venv/bin/python \
  scripts/serve_policy.py --port 8000 policy:checkpoint \
  --policy.config=train_ours \
  --policy.dir=/root/autodl-tmp/sla/ckpt/train_ours/ours1_10k/9999
```

注意 `--port` 必须写在子命令 `policy:checkpoint` **之前**（tyro 的 union 解析，写后面会报 unrecognized）。

### 通道

AutoDL 只映射 SSH 端口，用本地转发：

```bash
ssh -N -o ServerAliveInterval=30 -L 18000:127.0.0.1:8000 -p 14354 root@connect.bjb2.seetacloud.com &
```

### 客户端

`run_v2.py` 新增 `--policy remote --server 127.0.0.1:18000`：
- 观测：腕部帧缩到 224×224（三路填同一帧）+ `[ID2..ID6, ID1]/1000` + prompt
- 服务端返回 50 步**绝对位形**（脉冲/1000），客户端按轴减当前值还原成每步增量
- 实测：连接 0.15 s，稳定推理 **0.78–1.05 s/步**（首次 JIT 29 s，服务重启后第一帧会慢）

依赖只加了 `msgpack`（装到 `.pydeps/`，未动全局环境）和仓库内自带的 `sla_integration/openpi_client`。

### 真机命令

```bash
python3 scripts/run_v2.py --policy remote --steps 30 --min-id5 420 --close-id5 500
```

薄物体（笔/眼霜/唇膏）改 `--min-id5 280`。

## 首次真机成功（2026-11-09 04:30）

`data/real_runs/v2_20261109_043056`：红木块，`--policy remote`，success=true。
闭爪 286→506（每步 +31~40），506→515（+9）、515→516（+1）判接触，ID1=516，抬升后 Δ0，木块跟起。

对照：同日 local BC 的 9 次里 2 次成功（22%），失败模式是 ID1 停在 366/451/621（夹空）。

对比工具：`scripts/compare_runs.py`（读 `data/real_runs/*/result.json`，输出每次的成功/ID1/闭爪深度与各 policy 成功率）。

## 真机三次运行（2026-11-09 04:30 / 04:44 / 04:47）

| 运行 | 物体 | 结果 | 闭爪时 ID5 | 闭爪 ID1 | 判读 |
|---|---|---|---|---|---|
| 04:30 | 红木块 30 mm | **成功** | 500 | 516（被挡住） | 正常 |
| 04:44 | 小橘子 | 失败 | 451 | 624（空夹） | 下探到位后重试没张开夹爪 → 脚本 bug |
| 04:47 | 小橘子 | 失败 | 595（= HOME） | 624 | step 0 就要求闭爪，在 HOME 高度合空 |

### 04:47 的根因

`steps.jsonl` 只有一行：step 0 的 move 是 `Δ1 +249 / Δ5 -100 / Δ3 +95`，`wants_close` 立即触发，
夹爪在 HOME 闭合。同一帧重新采样 6 次，模型都给出 `Δ5 -57 ~ -99`、`Δ1 -41 ~ +16`，**没有一次要闭爪**。
也就是说这是 π0.5 采样方差导致的一次坏样本，不是稳定行为。

### 已加的三道保护

1. `--min-approach 60`：未从起点下探 60 pulse 前，闭爪请求一律改为强制下探。
2. 空夹重试前先张开到 `--reopen-id1 300`（04:44 那次的重试因此白白浪费）。
3. 首步所有轴预测 <25 pulse 时警告"物体可能不在视野"。

### 橘子本身有数据

`orange_55mm` 16 集（不是新物体），示范首次闭合 ID5 中位 377（288–445），最终 ID1 中位 433（407–463）。
用 10k 模型在这 16 集上做开环评估：逐帧 MAE ID1 **12.4**、ID5 11.8、ID6 3.7、ID2 3.9；
开环 net MAE ID1 102.8、ID5 95.6。
→ 模型见过橘子，逐帧闭合量学得很好；差的是长程累计（部分集会少闭 100+ pulse）。

## 磁盘事故（2026-11-11）

第一次 10k 训练在最后一步保全失败：

```text
ValueError: RESOURCE_EXHAUSTED ... 9999.orbax-checkpoint-tmp-4 ... No space left on device
```

原因：`/root/autodl-tmp` 只有 50 GB，`ours3` 的 5000 与 9999 各约 7 GB，加
`ours2` 8.9 GB、`SLA_base` 12 GB、数据 1 GB，正好爆掉。第 5000 步存档完好，训练进程本身没崩。

处理：删 `checkpoints/SLA_base/params`（12 GB，resume 时用不到），`--resume` 从 5000 续到 9999。
恢复 base 权重：

```bash
hf download haofuly/SLA_base --repo-type model --local-dir /root/autodl-tmp/sla/checkpoints/
```

以后每次开训前先 `df -h /root/autodl-tmp`，需要 ≥ 2 × 7 GB 余量。
