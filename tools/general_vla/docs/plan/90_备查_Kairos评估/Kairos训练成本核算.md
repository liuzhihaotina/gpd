# Kairos 3.2 后训练：显卡/时长/成本（v2，2026-12-13 修正）

v1 的 785–1,570 GPU·h 是按 FLOPs 推测的；现找到官方**实测锚点**，以其为准。

## 0. 官方实测锚点（docs/EXAMPLES.md 第 134 行）
> Training takes about **2.6 s per step on 32 A800 GPUs** (about **11 hours for 15000 steps**).

即 **352 GPU·小时 / 15k 步**（该示例 GLOBAL_BATCH=64，每卡 2）。

| 配置 | 每步 | 15k 步墙钟 | GPU·h | 成本 @¥7/9/12 |
|---|---|---|---|---|
| 32×A800，batch 64 | 2.6s | **11h** | 352 | ¥2,464 / 3,168 / 4,224 |
| 8×A800，batch 64（8/卡） | 10.4s | 43h | 352 | 同上（成本不变） |
| 16×A800，batch 256（默认配置） | ~4× | ~44h | ~1,400 | ¥9.8k / 12.6k / 16.8k |

**结论：批大小决定成本，卡数只决定墙钟。** 我们数据量小，用 **batch 64** 就够（batch 256 对 1.8k 窗口是一秒一个 epoch，纯浪费）。

## 1. 决定性数据事实：现有 857 集只有 1,829 个可用窗口

加载器（`kairos/datasets/lerobot_posttrain_dataset.py:311`）：
```python
windows = n - self.horizon          # rows t0..t0+horizon 必须存在
if windows <= 0: continue           # 不够长就整集丢掉
...
if not self.items: raise ValueError('no episode is longer than the action horizon')
```
且 `action_horizon` 必须是 `4 × video_action_ratio = 16` 的倍数 → **最小 16，不能是 10**。

实测我们 857 集：行数 min 4 / **中位 16** / max 48。

| horizon | 可用窗口 | 说明 |
|---|---|---|
| 16 | **1,829** | 只有 n≥17 的集贡献；中位 16 的集全部作废 |
| 32 | **75** | 基本等于 0 |

batch 64 + 1,829 窗口 → 每 epoch 约 29 步；15k 步 = **500+ epoch**，必然过拟合。所以真实可用步数是 2k–4k（对应 47–94 GPU·h，**¥330–1,130**）。

修正判读：「10 步是高质量抓取」在任务层面成立，但**加载器层面它一个窗口都产不出**。要让 Kairos 用得上，必须把 tail 也录进去（现在 `place_back + 回 HOME` 跑了 5.6s 却不写 steps），或者采放置类任务（20–35 步天然更长）。

## 2. 能否 LoRA / 部分冻结
- 官方：**只训 DiT 5.29B（video 4.05B + action 1.24B），文本编码器 Qwen3.5-9B 与 Wan2.2 VAE 全冻结**。所以不是「14B 全参」，11.8B 是冻结的。
- **仓库没有 LoRA 选项**，也没有「只训 action 流」的开关（只有 `KAIROS_SIMPLE_WAM / CO_DENOISE / UAS_INPUT_MASK` 三个行为开关）。
- 自己加 LoRA 理论可行，但：EMA 是按 5.29B 做的、flex-attention 是自写 kernel、UAS 映射变更属结构性改动。无先例、无验收标准，风险自负。
- 便宜且官方支持的省法只有两个：**降 batch**（不省钱只省显存）、**降步数**（省钱但影响收敛）。

## 3. 三路相机可行性（官方文档已明说）
```python
cameras=['observation.images.top', 'observation.images.wrist'],  # concatenated left to right
```
- 支持 1..N 路，**左到右拼接** → 统一缩放高度 → 强制缩到 **448×256**。
- 原文：「released model saw many camera layouts in pre-training; **one head or wrist view works**」。

所以三路可行，但**像素预算是固定的**：

| 路数 | 每路分辨率 | 相对单路信息量 |
|---|---|---|
| 1（腕） | 448×256 = 114k px | 100% |
| 2（外视+腕） | 224×256 = 57k px | 50% |
| 3（外视+腕+深度） | **≈149×256 = 38k px** | 33% |

代价：我们腕部抓取像素目标是 (378,341)（848×480 下），缩到 149×256 后横向 5.7× 降采样 → 抓取对准精度直接受损。

「多视角越多越好」在**token/像素预算固定**时不成立——是分辨率换覆盖。且深度编码图（`*_depth_rgb.jpg`）本质是伪彩色 RGB，人类第一视角预训练语料里没有这种图，可能白占一个槽位。建议先 2 路（外视+腕），深度靠 state 里的 object_height 维度补。

## 4. 能不能直接拿来零样本跑
- **严格意义不能**：OmniUAS 256 维输出要映射到我们 6 维关节，映射写在 config 的 `EMBODIMENT` 块（`arm_joint.left: ('observation.state',[0..4])`、`gripper.left: ('observation.state',[5])`），并要用**我们的数据**算 q01/q99（`compute_uas_stats.py`）。没有这一步，动作出不来。
- 映射一配好，**离线探针可以做**：喂我们的帧，算 chunk MAE 对演示（参照 ours20a 教师 8.3 pulse）。成本 1×A100 × 1–2h ≈ ¥20。
- **真机零样本预期差**：新本体（5-DOF、无腕侧摆）+ 深度伪彩第三视角 + 我们的 30Hz 脉冲语义。论文的 62% 零样本是 **G1 后训练之后换新任务**，不是新本体直接跑。
- 部署另外要解决：bf16 30GB 装不下 5070 Ti，须 DiT W8（~12.2GB），推理 1–2s/次。

## 5. 建议顺序（花钱从少到多）
1. **G1 链条验证**（1×A100-80G，2h，≈¥20）：装环境 → 加载 base → 配 EMBODIMENT 映射 → 1 步训练 → 1 次推理。验证「能不能跑通」而不是「好不好」。
2. **离线能力探针**（同上机，1h）：1,829 窗口上算 chunk MAE。若远离教师量级 → 必须后训练；若接近 → 直接进部署验证。
3. **最小后训练**（batch 64，2k–4k 步，47–94 GPU·h，≈¥330–1,130）：先补采长轨迹（≥17 行），否则只有 1,829 窗口。
4. **完整后训练**（15k 步，352 GPU·h，¥2.5k–4.2k）仅在数据量够（≥10k 窗口）时才有意义。
5. 抬之前先做 SLA_base 的 H2（多样任务零演示），¥10 级，可能直接省掉上面全部。

## 6. 磁盘
`SAVE_STEPS_OPT` 每份训练状态 **~120GB**（LIBERO 示例用 3000 步间隔，共约 750GB）。15k 步 / 1500 间隔 = 10 份 = 1.2TB → 必须边跑边删，或把间隔放大到 3000–5000。
