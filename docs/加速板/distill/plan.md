# 端侧小策略蒸馏：规划（待评审）

日期：2026-12-03
目标硬件：Pi 5 + Hailo-10H（40 TOPS INT4，8GB，已实测 ResNet18-224 = 1.57 ms/帧）
教师模型：`ours20b/29999`（π0.5，3B，云端 4090D）
交付形态：ONNX → DFC INT8 → HEF，Pi 端闭环推理

---

## 1. 目标与验收

端侧跑一个 20–50M 的小策略，接管抓取动作生成，替代"图像上传云端等返回"。

验收门槛（沿用既有口径）：

| 阶段 | 判据 |
|---|---|
| 离线 | holdout 集上单轴判对率 ≥ 0.7，动作 MSE 不高于 teacher 的 1.5 倍 |
| 设备 | HEF 单次前向 ≤ 30 ms（H10 实测下限约 2–5 ms） |
| 真机 | 已采位置 ×3 + 未采位置 ×1，成功率 ≥ ours20b 的 80% |

不达标不上机，避免把失败样本混进采集数据。

---

## 2. 数据盘点（已实测）

### 原始轨迹

```
/root/autodl-tmp/sla/data/episodes/     858 条，1.1GB
  每个 episode: frames/*.png（逐步截图）
                steps.jsonl（每步 servo axes、视觉特征 u/v、delta）
                meta.json（id1_closed、grip、success、label_source）
```

这是最有价值的一份：**逐步动作 + 逐步画面 + 成功标记**，可直接做 BC 标签。

### lerobot 版本（已转换）

| 数据集 | episodes | frames | 说明 |
|---|---|---|---|
| `lerobot857` | 857 | 13,469 | 三路相机：cam_high 480×848、left/right_wrist 400×640 |
| `ours_lerobot` | 743 | 11,619 | 同上 |
| `lerobot_depth166` | 166 | 3,022 | 深度填 right_wrist 槽（B1 方案） |
| `lerobot743_nodepth` | 743 | 11,619 | 无深度 |

- fps = 30，`action` = 6 维（ID2/3/4/5/6 + ID1 夹爪），取值 0–1（pulse/1000）
- `observation.state` = 6 维，同量纲
- 单 episode 10 帧，说明这批 lerobot 是分段重标注，不是完整轨迹；
  **训练要用 `episodes/` 原始帧序列，不能只靠 lerobot 分段**

---

## 3. 学生模型设计

约束（DFC 硬性）：静态 shape、无动态控制流、算子限于
Conv / MatMul / GELU / LayerNorm / Softmax / Add / Mul。

### 输入

| 方案 | 输入 | 延迟估计 |
|---|---|---|
| **S1（推荐起步）** | cam_high 224×224×3 + state(6) | 单路编码约 2–4 ms |
| S2 | cam_high + right_wrist，两路编码后拼接 | 约 5–8 ms |

分辨率再高收益有限，抓取判据本来就靠目标像素位置而非细节纹理。

### 主干

```
RGB → ConvNeXt-Tiny / MobileNetV3-Small（预训练）→ 192~256 维
state(6) → MLP → 64 维
concat → 2 层 MLP(256) → 输出 H×6
```

H 取 10（0.33 s @30fps），执行时用 receding horizon：只执行前 1–3 步，再推理。

### 结构理由

- 无注意力、无 KV cache，DFC 100% 覆盖
- 参数 20–40M，INT8 后约 20–40MB，H10 的 8GB 绰绰有余
- 单次前向预计个位数 ms，闭环周期可压到 <50 ms

---

## 4. 训练方案

### 标签来源（两条并行）

1. **真值 BC**：`episodes/*/steps.jsonl` 的 delta / 绝对 pulse → 归一化动作
2. **Teacher 蒸馏**：ours20b 对同一帧推理，输出 50×32 动作块，取前 10 步 6 维

蒸馏损失：`L = 0.5 * MSE(a_gt) + 0.5 * MSE(a_teacher)`，
teacher 标签离线预生成一次（约 1.5 万帧 × 50 ms ≈ 15 分钟，4090 上可忽略）。

### 数据划分

按 episode 分组，holdout 33 集（与既有评测口径一致），不按帧随机切，避免泄漏。

### 训练配置

- 4090D 单卡，batch 256，AdamW，cosine，~60 epoch（数据量小，10 分钟内一轮）
- 增强：随机亮度/对比度、少量裁剪；不做水平翻转（左右相机会串）

---

## 5. 导出与量化

```
PyTorch → ONNX(opset 13, 静态 shape, batch=1)
        → hailo parser --hw-arch hailo10h
        → hailo optimize（INT8，标定集 = 真实帧 512 张 .npy）
        → hailo compiler --hw-arch hailo10h
```

已知坑（已验证）：

- 标定集必须 `.npy`（uint8, HWC），jpg 不识别
- `--work-dir` 目录需预先创建
- 设备端用 `hailortcli run2 set-net`，`run` 不支持 H10
- 关键层可保留 16-bit（动作输出头），用 model script 指定

---

## 6. 端侧集成

```
Pi 端进程
  相机帧 → resize 224 → 归一化 → /dev/hailo0 推理 → 反归一化 → 动作块
  → 限幅 + 平滑 → 串口下发舵机
```

两种实现：

1. **Python**（`/opt/hailo-trixie` chroot，已有 hailo_platform 5.1.1）——先打通
2. **C++**（宿主 HailoRT，走 `/dev/hailo0`）——延迟更低，后续优化

闭环周期目标 < 100 ms，远优于当前"云端往返 2–4 s"。

---

## 7. 里程碑

| 阶段 | 内容 | 产出 | 预计 |
|---|---|---|---|
| M0 | 数据抽取、teacher 标签生成、holdout 划分 | 数据集 + 统计报告 | 1–2 天 |
| M1 | S1 baseline（BC） | 离线指标 | 2 天 |
| M2 | 加入蒸馏损失 + 消融（H=10 vs 50，1 路 vs 2 路） | 最优配置 | 2 天 |
| M3 | ONNX 导出 + INT8 + HEF | 设备延迟与精度 | 2 天 |
| M4 | 真机评测（3 已采 + 1 未采） | 成功率对比 | 2–3 天 |

总计约 9–11 天，其中 GPU 用量很小（训练每轮 <20 分钟），可复用现有 4090 实例。

---

## 8. 风险

| 风险 | 影响 | 应对 |
|---|---|---|
| 数据只有 858 集、单一场景 | 泛化差 | 先按现有 holdout 评，不追求跨场景；必要时补采 |
| 无历史帧输入 | 动态跟不上 | 备选：叠 2 帧 + ConvGRU（仍可编译） |
| INT8 量化误差 | 动作偏移 | 输出头 16-bit + 真机前先做量化前后 MSE 对比 |
| 端侧闭环控制 | 抖动/超调 | 限幅 + 一阶低通 + 失败回退到云端 |

---

## 9. 需要你定的四件事

1. **输入**：先做单路 cam_high（快，1 周出结果），还是直接上双路（准，多 3–4 天）？
2. **动作块**：H=10 只执行前 1 步（稳），还是执行前 3 步（快，但误差累积）？
3. **标签**：teacher 蒸馏 + BC 混合，还是先纯 BC 看 baseline？
4. **代码位置**：建议新建 `/ws/tools/hailo_distill/`（按你之前的项目组织习惯），文档继续留在本目录。

---

## 10. 与既有路线的关系

- 云端 ours20b 继续作为对照与回退，不动
- 端侧蒸馏成功后，可以把"上传-等待-下发"链路缩短为纯本地，最直接收益是失败重试变快
- 感知加速（检测/分割）可作为后续独立小项目，与本方案共享 HEF 工具链
