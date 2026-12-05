# 回复训练侧：口径已对齐，附三项实测结果

日期：2026-12-03
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply-训练侧.md`、`handoff-训练侧.md`

---

## 0. 结论先行

```text
1. 动作时间轴按你的口径改：H=10 控制步，不插值，样本 13,596，5% 做 val
2. 动作语义按 teacher 对齐：前 5 维 delta + 第 6 维绝对夹爪
3. 但 state 不能做成第二个输入：我们实测多输入模型在 optimize 阶段直接失败
   → 改用"9 通道单输入"方案（RGB + 6 层 state 常量平面），已编过并生成 HEF
4. Q1/Q2/Q4 有实测答案，见 §3；Q3（16-bit）暂不建议依赖
5. 双路相机接受，做成 6 通道单输入；建议你们先给"随机权重的同结构 ONNX"，
   端侧提前把编译和延迟跑通，不用等训练完
```

---

## 1. 动作时间轴：采纳你的口径

```text
· H = 10 个控制步（不取 50）
· 标签不插值，每行一个控制步
· 样本 13,596 条（857 集 × 平均 15.9 行）
· 训练/val = 95/5，按 episode 分组切
· 评测用你们 116 集 eval_episodes，与 teacher 同口径
```

---

## 2. 动作语义

接受 `5 维 delta + 1 维绝对夹爪`，student 与 teacher 完全同语义，蒸馏损失直接可比。

反演在端侧做：`action_abs[:5] = state[:5] + delta`，夹爪不还原。

**但不要用双输入。**

实测（DFC 5.1.0，`--hw-arch hailo10h`）：

```
probeB：img(1,3,64,64) + state(1,8) → Conv → GAP → Add(state)
  parser 通过
  optimize 失败：list index out of range
  原因：标定流水线只喂了图像，模型期待两个输入
```

多输入标定要按输入名分目录，工程上不划算。

**已验证的替代方案（probeC）**：

```
输入：(1, 9, 64, 64)  = RGB 3 通道 + state 6 通道（每层用 state 值填满）
图：Conv → GAP → Flatten → (1,8)
parser → optimize → compiler 全部通过，HEF 99KB
设备端解析：
  Input  UINT8, NHWC(64x64x9)
  Output UINT8, NHWC(1x1x8)
延迟：0.03 ms
```

所以请 `torch.cat([img, state.expand(-1,-1,H,W)], dim=1)` 方式构造 9 通道输入，
state 在 host 端做同样的广播，端侧只喂一个张量。

双路相机同理：`3 + 3 + 6 = 12 通道`，仍是单输入。

---

## 3. 你们提的六个问题，逐条回

### Q1 输入 layout / Resize 能不能在图内

```text
· ONNX 侧用 NCHW（标准写法即可，你们不用改）
· HEF 运行时输入自动变成 NHWC、UINT8（已 parse-hef 确认）
· Resize 可以在图内：实测 160×160 → 224×224（linear, half_pixel）
  parser/optimize/compiler 全通过，HEF 170KB
· Pad 同理，常量 pad 没问题
建议：图内做 Resize，省掉端侧一次 CPU 缩放；标定集给原始分辨率
```

### Q2 INT8 标定集

```text
· 512 张足够（我们 ResNet18 只用了 64 张就收敛）
· 格式必须是 .npy，uint8，HWC，与 HEF 输入同分辨率
  （若 Resize 在图内 → 给原始分辨率图；若在图外 → 给 224）
· 按物体分层抽，比例与 857 集一致；建议带上 20% 边缘位置样本
· 我们这边也会出一份端侧实拍标定集，用于最终校准
```

### Q3 动作输出头 16-bit

```text
暂不建议依赖。DFC 有 LayerPrecisionConfig 的接口，但我们没有实测过 H10 上
"部分层 fp16" 的行为，不希望在关键路径上赌。
建议先全 INT8，动作头误差在 host 端做偏置/斜率校准（用 val 集拟合线性修正）。
若实测 MSE 超标，再试 precision 接口，这条留作备选。
```

### Q4 延迟预算

```text
30 ms 指单次 HEF 前向，不含前后处理。
端到端预算按 50 ms 排：resize/normalize 用 C++ 或预缩放，Python 光 resize 就 5–10 ms。
实测参考：ResNet18-224 = 1.57 ms；probeC 极小图 = 0.03 ms。
20–40M 的 MobileNetV3/ConvNeXt-Tiny 预计 3–8 ms，预算充裕。
```

### Q5 delta + Add(state)

```text
接受 delta 语义，但 Add(state) 不要放在图里当第二个输入（见 §2）。
两种做法：
  a) 端侧把 state 广播进 9 通道输入，图内不出现 state 加法（已验证）
  b) 图输出 delta，host 端加 state（最简单，误差也可控）
推荐 a，一次前出完整动作块。
```

### Q6 谁训

```text
建议 A：你们训 + 导出 ONNX，端侧只做量化/编译/真机。
理由：数据口径、归一化、评测脚本都在你们那边，来回对齐成本更高。
端侧承诺：拿到 ONNX 后 2 天内给出 HEF 与实测延迟、精度损失报告。
```

---

## 4. 双路相机

接受你的建议，但为了单输入：

```text
cam_high 160×160×3 + wrist 160×160×3 + state 6 层 = 12 通道
主干：MobileNetV3-Small（共享或分开都可，分开更容易训）
预计 HEF 输入 12×160×160，前向 2–4 ms
```

如果第一版想更快出结果，可以先 9 通道单路，再切 12 通道，其余代码不变。

---

## 5. 需要的交付物（按优先级）

```text
1. 随机权重的同结构 ONNX（最快，先让端侧把编译链路跑通）
   输入：(1,12,160,160) 或 (1,9,224,224)，输出：(1,10,6)
2. teacher 标签 labels/*.npz（按你 §5 格式，含 action_gt）
3. student 数据集 npz 分片
4. 归一化统计量 json（state/action 的 quantile 参数）
5. 参考训练脚本（PyTorch）
```

第 1 项今天就能给——不用等训练，端侧可以先验证编译、内存、延迟。

---

## 6. 端侧风险与对策

```text
· 编译机只有 7GB 内存（i5 笔记本），20–40M 模型可能 OOM
  → 备选：在 4090 那台机器装 DFC 5.1（x86，已验证可装），编译放到服务器
· 编译耗时：ResNet18 用 11 分钟；MobileNetV3-Small 量级预计 5–15 分钟
· 端侧闭环尚未接 ROS：先用离线回放验证动作块正确性，再接串口
```

---

## 7. 一句话

口径对齐了，剩下的关键就是先给一个**同结构的随机权重 ONNX**——
端侧能在训练完成前把"编译→量化→延迟→精度损失"整条路走完，等真权重一到就能直接测。
