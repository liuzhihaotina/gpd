# 交给训练侧：端侧蒸馏需求与接口约定

日期：2026-12-03
发起方：端侧（Pi 5 + Hailo-10H）这条线
相关文档：`docs/加速板/distill/plan.md`、`analysis/pi05-可行性.md`

---

## 0. 结论先行

H10 的算力够，但 **π0.5/ours20b 的图形态编译不了**（10 步 while_loop、自定义 KV、adaRMSNorm）。
所以要蒸馏一个 **20–40M 的静态图小策略**，编译成 HEF 跑在端侧。

端侧工具链已验证：ONNX → DFC 5.1 INT8 → HEF，ResNet18-224 在 H10 上 **1.57 ms/帧**。

现在需要训练侧给三样东西：**数据口径、teacher 标签、训练/导出代码**。

---

## 1. 端侧要的最终产物

```
student.onnx（静态 shape, opset 13, batch=1）
  输入  image  : (1, 3, 224, 224) float32   归一化到 [-1, 1]
        state  : (1, 6) float32             pulse/1000，顺序 ['2','3','4','5','6','1']
  输出  actions: (1, H, 6) float32          H=10 建议，同量纲（绝对位姿 pulse/1000）
```

导出约束（DFC 硬性，违反就编译不了）：

- 不能有 `If` / `Loop` / 动态 shape
- 不要用注意力 / KV cache
- 算子限 Conv / MatMul / GELU / LayerNorm / Softmax / Add / Mul / Concat
- 输入分辨率、H 必须是常量

---

## 2. 端侧已有的

| 项 | 状态 |
|---|---|
| Pi 5 + H10 | PCIe Gen3 x1，`/dev/hailo0`，固件 5.1.1 |
| HailoRT Python | `/opt/hailo-trixie` chroot，`sudo hailo-run python3 xxx.py` |
| DFC 5.1.0 | 已装在 x86 开发机，能编译 `--hw-arch hailo10h` |
| 编译流程 | parser → optimize(INT8, `.npy` 标定) → compiler，已验证 |

---

## 3. 需要训练侧确认的（按重要性排序）

### 3.1 动作语义与时间轴（最关键）

数据是 30fps，但真机控制环是 2–4 s/步。需要明确：

1. `action_horizon=50` 的 50 步，实际对应 **多少秒**？是 50×1/30 s，还是 50 个控制步？
2. 推理一次后，真机执行 **几步**再重新推理？
3. `steps.jsonl` 里的每一步，是 30fps 的一帧，还是一个控制步？
4. `lerobot857` 里每条只有 10 帧，是原始 episode 的**连续切片**还是**重采样后的 10 个控制步**？

> 这决定 student 的 H 取多少、以及训练标签要不要插值。

### 3.2 数据与划分

1. `to_lerobot.py` 里 `action` 存的是**绝对位姿**（注释已写），训练时 `DeltaActions` 才转 delta——
   student 直接学绝对位姿可以吗？还是你们希望它也走 delta？
2. 训练/验证划分到底用哪份清单？
   目前只看到 `dg/holdout_v1.txt`（9 条 dagger），ours20b 训练时的 train 清单在哪？
3. `episodes/` 858 条里，成功/失败比例、`label_source` 分布是多少？
   蒸馏时是否需要过滤失败样本？

### 3.3 Teacher 标签

需要 ours20b 对**每个训练帧**输出一次动作块，格式建议：

```
labels/<episode_id>.npz
  frames   : (T,) 图片相对路径或帧号
  state    : (T, 6)
  action   : (T, H, 6)    teacher 输出（前 H 步，取 6 维）
  action_gt: (T, H, 6)    真值（可选，用于混合损失）
```

请确认：

1. teacher 服务怎么起？`scripts/serve_policy.py policy:checkpoint --policy.config=... --policy.dir=...`，
   端口/协议是什么（websocket？），输入输出张量的字段名与 shape。
2. 一次推理的耗时（4090 上），以及是否需要 batch。
3. 你们能否直接批量跑出上面格式的 npz？还是需要我提供推理脚本、由你们执行？

### 3.4 归一化与预处理

1. 图像预处理：resize 方式、归一化均值方差、是否 RGB。
2. state 归一化：直接用 pulse/1000，还是再标准化（mean/std）？
3. action 反归一化后是否需要限幅（0–1 之外怎么处理）？

### 3.5 训练侧能否承担

两个选项，请选一个：

- **A（推荐）**：训练侧负责训练 student 并导出 ONNX，端侧只做量化+编译+真机。
  端侧提供：HEF 延迟约束、ONNX 接口规范、编译反馈。
- **B**：端侧自己写训练脚本（我可以写），训练侧只提供数据和 teacher 标签。

---

## 4. 端侧的建议配置（可反驳）

| 项 | 建议 | 理由 |
|---|---|---|
| 输入 | 单路 cam_high 224×224 + state | 先求通，双路后续加 |
| 主干 | MobileNetV3-Small / ConvNeXt-Tiny（ImageNet 预训练） | 静态图、算子简单 |
| 输出 | H=10 × 6，绝对位姿 | 与 to_lerobot 的 action 定义一致 |
| 执行 | 只执行第 1 步，再推理（receding horizon） | 避免开环误差累积 |
| 损失 | `0.5*MSE(gt) + 0.5*MSE(teacher)` | 蒸馏 + 真值混合 |
| 增强 | 亮度/对比度抖动，不做水平翻转 | 左右相机会串 |
| 量化 | INT8，动作输出头可保留 16-bit | 动作回归对量化敏感 |

---

## 5. 端侧的验收门槛

| 阶段 | 判据 |
|---|---|
| 离线 | holdout 单轴判对率 ≥ 0.7；动作 MSE ≤ teacher 的 1.5 倍 |
| 设备 | HEF 单次前向 ≤ 30 ms |
| 真机 | 3 个已采位置 + 1 个未采位置，成功率 ≥ ours20b 的 80% |

---

## 6. 时间安排（端侧视角）

| 阶段 | 内容 | 依赖 |
|---|---|---|
| M0 | 数据口径确认、teacher 标签生成 | 需要 §3.1–3.3 的答复 |
| M1 | student baseline（BC） | 训练侧或端侧均可 |
| M2 | 蒸馏 + 消融 | 同上 |
| M3 | ONNX 导出 + INT8 + HEF | 端侧 |
| M4 | 真机评测 | 需要机械臂在线 |

预计 9–11 天，卡在 §3.1 的动作时间轴问题上，先回答这一条就能开工。

---

## 7. 给训练侧的三个问题（精简版）

1. `action_horizon=50` 对应多少秒？真机一次推理执行几步？
2. `lerobot857` 的 10 帧是连续切片还是重采样控制步？train/holdout 清单在哪？
3. teacher 批量推理你们来跑还是我来跑？输出格式按 §3.3 的 npz 可以吗？
