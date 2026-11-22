# SLA 论文调研 + 复现可行性（2026-11-08）

## 1. 论文事实（已核实，直连与代理均可达）

| 项 | 内容 |
|---|---|
| 标题 | SLA: Scaling Spatial-Language-Action Model via Continual Pre-training |
| arXiv | 2611.08373v1，2026-11-05 提交，cs.RO |
| 单位 | 港科广（HKUST-GZ）、OLA Dimensions、BAAI、清华 |
| 项目页 | https://sla-team.github.io/omnisf_projectpage （`embodiedsla.github.io` 也指向同一页） |
| 代码 | https://github.com/OpenHelix-Team/Spatial-Forcing （`SLA/` 目录，342 stars，11-07 仍在更新） |
| 权重 | HF `haofuly/SLA_base`、`haofuly/SLA_training_component`（OmniVGGT + DINOv2）、`haofuly/SLA_real_world_demo`（300 条真实演示） |
| 基座 | π0.5（openpi 代码库，uv 管理） |
| 3D 教师 | OmniVGGT（arXiv 2511.10560，https://github.com/Livioni/OmniVGGT-official），基于 VGGT，可吃 RGB + 相机内外参 + 深度 |

**方法**：在 π0.5 上做持续预训练。动作预测之外，加一条辅助损失，把 VLA 中间层视觉 embedding 对齐到冻结 3D 感知模型（OmniVGGT）的空间表征；用 feature-dependent gates 在多层之间自适应加权；教师端可用部分深度/相机标定；概率性 state dropout 迫使策略依赖视觉。所有辅助模块只在训练时存在，**推理架构与 π0.5 完全一致**。

**对齐损失的消融**（论文 Table 10，RoboTwin，同一 ckpt 只改 post-train 的空间监督）：
不加对齐 31.8% → RGB-only OmniVGGT 教师 42.8% → 教师额外吃到相机内外参 46.0%。
即"加空间监督"本身值 +11pp，标定再值 +3.2pp。

**数据**：171.4 万集 / 1504 任务 / 14330 小时（InternData-A1 630K、AgiBotWorld 168K、RoboCasa365 630K、RoboCOIN 183K、DROID 95K、MolmoAct 7.9K）。持续预训练语料未公开（README TODO 里明确写 ❌）。

**结果**：LIBERO-Plus 87.4；RoboTwin Clean2Random 72.3；RoboCasa-Panda 68.4（**每任务只用 50 条下游演示**，优于用 300–3000 条的对比方法）；RoboDojo-Real 33.9（π0.5 为 12.8）；真实双臂 8 种条件平均 83.8%，比 π0.5 高 24.0 个百分点。数据缩放实验：两个阶段都加空间对齐，在每个数据比例下都最好。

## 2. 对本项目能直接用的三点

### 2.1 结论层面：数据量不是下一个瓶颈

论文的数据效率结论是"有了空间预训练，50 条/任务就够"。本项目 339 集、按物体约 20–35 集，已在同一量级。
本项目自己的证据更直接：v5 在 55 集新数据上的开环 net 误差 ID1 19.0 / ID5 17.0 / ID6 1.7 pulse，说明**当前 44 MB 的 ResNet18 行为克隆已经把示范拟合得很紧**，失败发生在执行侧（见第 3 节），不在表征侧。
→ 继续堆同类采集，边际收益低。

### 2.2 方法层面：可搬到小模型的两件事，成本从低到高

1. **state dropout**（≈5 行）：训练时以概率 p 把 pose 输入置零/加噪，迫使视觉分支承担更多信息。我们现在的 pose 输入包含 ID1 回读，模型很容易走"不看图、只看回读"的捷径，这正是贴物体时横向对齐差的一个可能来源。
2. **冻结 3D 教师的特征对齐**（2–3 天）：在 encoder 特征上加一条到深度/3D 表征的对齐损失，只在训练时使用，推理零开销。本机 `pure_vision_grasp/scripts/d435i_align.py` 表明 D435i 深度已可用；也可用单目深度模型当教师，省掉相机标定。收益不确定，但这是 SLA 的核心思想里唯一能塞进 44 MB 模型的部分。

### 2.3 不能直接复用的部分

| 障碍 | 说明 |
|---|---|
| 推理算力 | π0.5/SLA 是 3B 级，本机无 GPU，`run_v2.py` 的推理必须 CPU 实时。CPU 上 3B 不可能跑到可用的控制频率 |
| 构型 | 我们 5-DOF + 单腕部相机；SLA 的落地方案是双臂多视角人形/协作臂 |
| 数据 | 持续预训练语料未公开，只有下游 post-train 脚本（LIBERO-Plus / RoboTwin 格式） |
| 训练成本 | 即使 LoRA 微调，5090 32 GB 上跑 π0.5 也紧，且需要把 339 集转成 LeRobot 格式 + 动作空间重映射（6→7 维、无夹爪力矩） |

## 3. 真机失败的证据（v5 三次运行，2026-11-08 07:35 / 07:38 / 07:46）

| 运行 | 步数 | 闭爪时 ID5 | 闭爪后 ID1 | 抬升结果 |
|---|---|---|---|---|
| 07:35 | 4 | 362 | **366** | 空夹 |
| 07:38 | 13 | ~418 | 503 | 未抓起 |
| 07:46 | 4 | 407 | **451** | 空夹 |

55 集新专家数据里，同样物体（10 mm 笔 / 15 mm 眼霜 / 20 mm 唇膏）夹到位时 ID1 = 630 / 624 / 580，30 mm 方块 ≈ 503。
专家第一次大闭合（ΔID1 > 100）时的 ID5：p10 270 / 中位 307 / p90 420，**23 次里 0 次发生在 ID5 > 450**。

→ 两处执行缺陷，与模型无关：

1. **闭爪只发一次**。`run_v2.py` 原来预测要闭爪就发一条 `open` 到 `ID1+move`，读回 366/451 就判定"闭完"，直接抬升。物体在 580–630 才被夹住，所以 366/451 等于空夹 → "松松地划过了"。
2. **闭爪没等深度到位**。07:46 在 ID5 407 就闭（专家中位 307），夹爪在物体上方合拢。

## 4. 已改（`scripts/run_v2.py`）

| 改动 | 说明 |
|---|---|
| 用服务端已有的 `grab` 接触探测 | `{"cmd":"grab","open_to":当前ID1,"close_to":--max-id1,"step":50,"contact_advance":10}`，逐段 +50 直到夹爪推进 < 10 pulse（接触），返回 `contact/stall_id1/trail`；不再一次到位 |
| 深度门 `--close-id5`（默认 400） | 模型要闭爪但 ID5 > 400 时，本步改为下探到门限，不闭爪 |
| `--max-id1`（默认 640） | 闭爪探测上限；660 是舵机极限 |
| 抬升后验证 | 抬 ID3 −30 后再读 ID1，增长 > 20 pulse 判为滑脱 |
| `--close-mode single` | 保留旧的单次闭爪，便于对比 |

服务端 `resident_step_server.py` 的 `grab` 是现成的（含 trail 与 CONTACT/FREE 状态），本次**没有改服务器代码**。

## 5. 建议路线（按性价比排序）

1. **先修执行**（已改完）：真机重跑 `--min-id5 300 --close-id5 400`，看 10 次抓起率。专家数据说明 ID1 要到 580–630，这是唯一被证据支持的改动。
2. **补失败样本的针对性数据**（半天）：只在"接触时刻"附近补 20–30 集，采 ID1 从 450 继续压到 600 的过程（现在多数集在这段只有 1–2 帧，模型学不到"继续压"）。比无差别补 100 集便宜得多。
3. **state dropout**（1 小时）：改 `train_v2.py` 的 pose 输入，p=0.3 置零；对比 holdout 与新数据开环误差。
4. **再考虑 VLA 后训练**：只有当 (1)(2) 做完仍卡在 30% 以下，且能接受"推理搬到带 GPU 的机器"时才做。候选按落地难度：
   - ACT / Diffusion Policy（LeRobot，~80 M，CPU 可跑，改造成本最低，但表征能力弱于现方案之外没有明显增益）
   - SmolVLA（`lerobot/smolvla_base`，450 M，LeRobot 主线支持自定义机器人，需 LeRobot 数据集格式）
   - π0.5 / SLA（`openpi` + `haofuly/SLA_base`，3B，必须 GPU 推理）
5. **SLA 的"空间对齐"若要用**，只用它的辅助损失思想，套在现有 ResNet18 上，不要搬整套 π0.5。

## 6. 参考链接

- 论文：https://arxiv.org/abs/2611.08373
- 项目页：https://sla-team.github.io/omnisf_projectpage
- OmniVGGT：https://arxiv.org/abs/2511.10560 ，https://github.com/Livioni/OmniVGGT-official
- 代码：https://github.com/OpenHelix-Team/Spatial-Forcing/tree/master/SLA
- 权重合集：https://huggingface.co/collections/haofuly/sla-collection
- LeRobot（SmolVLA / ACT / Diffusion Policy）：https://github.com/huggingface/lerobot
- openpi（π0 / π0.5）：https://github.com/Physical-Intelligence/openpi

## 7. 权重可用性 + 部署算力（2026-11-08 补）

### 权重确实放出来了

`haofuly/SLA_base`：201 个文件、**12.47 GB**、orbax 格式（openpi/π0.5 检查点），最后更新 2026-11-08 03:20。
配套 `haofuly/SLA_training_component`（OmniVGGT、DINOv2）与 `assets/SLA_base/norm_stats.json`。
仓库给的是 LIBERO-Plus / RoboTwin 的 post-train 脚本，**自定义机器人要自己写 config + 把数据转 LeRobot 格式**。
结论：可以拿来后训练，但要走 openpi 全套（uv 环境、orbax 读写、动作空间与相机数对齐）。

### 显存（修正上一节的说法）

| 任务 | 显存 |
|---|---|
| π0.5 3B bf16 推理 | ~6.2 GB |
| 3B LoRA 微调（bf16 权重 + 适配器 + 梯度检查点） | **32 GB 够**，5090 可跑 |
| 3B 全参微调（AdamW fp32：12 + 12 + 24 GB） | 48 GB 起，实测需 80 GB 级 |

上一轮说"5090 上 LoRA 也紧张"不准确：紧张的是全参微调。租 A100/H100 80 GB 是为全参准备，不是 LoRA 必需。

### 树莓派 5 + AI HAT+ 2（Hailo-10H，8 GB）

- 规格：40 TOPS INT4 / 20 TOPS INT8，LPDDR4/4X，2.5 W 典型功耗，REST API 兼容 Ollama。
- 官方生成式示例：Qwen2-1.5B-Instruct，4-bit 权重 1.2 GB，9.45 tokens/s；VLM 支持 Qwen2-VL 级别。
- **跑不了 π0.5/SLA**：Hailo Dataflow Compiler 编译静态图，π0.5 是"视觉 tokenizer + LLM + flow-matching 动作专家（多步去噪）"，没有对应算子与动态控制流；即使把视觉主干编译过去，动作专家也得回 CPU，单步就是秒级。
- SmolVLA（450 M）同样不在 Hailo 支持列表，只能 CPU 跑（Pi5 约 1–2 s/步，而这个控制环本来就 2–4 s/步，勉强可用，但拿不到加速）。
- 我们的 44 MB ResNet18 策略能编译成 HEF，但本机 CPU 单步已 ~30–50 ms，收益接近 0。

**能用 AI HAT+ 2 的正确姿势**：把策略整个搬到 Pi 上跑（去掉 ssh 往返），而不是指望它加速 3B VLA。
