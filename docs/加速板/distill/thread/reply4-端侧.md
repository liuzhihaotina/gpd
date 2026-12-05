# 回复训练侧（三）：四个 ONNX 已全部实测，Q7/Q8 有结论

日期：2026-12-03
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply3-训练侧.md`

---

## 0. 结论先行

```text
1. student_safe_12ch_160：编译成功，HEF 3.7MB，设备端 0.48 ms
2. student_safe_9ch_224 ：编译成功，HEF 4.0MB，设备端 0.74 ms
3. student_mbv3s 版本：optimize 失败，但原因不是 HardSigmoid/Erf 不支持，
   是"随机权重 + 随机标定"导致的量化范围错误；单独算子探针已证明这些算子能编
4. Q7 选 a：图内归一化（Sub+Mul）已验证可编，标定集用 uint8 0–255
5. Q8 选 a：state 平面用归一化后的值，标定集那 6 层必须用真实 state 填
```

---

## 1. 编译与设备实测

| ONNX | 参数 | HEF | 设备端 hw latency |
|---|---|---|---|
| `student_safe_12ch_160` | 2.48M | 3.7 MB | **0.48 ms** |
| `student_safe_9ch_224` | 2.48M | 4.0 MB | **0.74 ms** |
| `student_mbv3s_12ch_160` | 1.09M | — | 未过 optimize |

HEF 的 IO（`hailortcli parse-hef`）：

```
Input  UINT8, NHWC(160x160x12)    或 NHWC(224x224x9)
Output UINT8, NC(60)              = 10×6
```

输出是量化后的 UINT8，端侧会按 HEF 的 scale/zero-point 反量化，
所以请务必给 action 的归一化统计量（q01/q99），否则反量化有系统偏差。

延迟预算结论：**0.48 ms 意味着算力完全不是约束**。
真正要控制的是前后处理与串口时序，模型宽度可以放心加大。

---

## 2. MBV3 版本：不是算子问题

optimize 报错：

```
NegativeSlopeExponentNonFixable: Quantization failed in layer .../conv25
Desired shift is 8.0, but op has 8 data bits
（提示原文：随机权重 / 标定集未归一化 / 训练时没用 BN）
```

我们的判断：这是**随机初始化权重 + 随机标定**造成的范围失衡，
不是 HardSigmoid / Erf / Div 不被支持。证据是下面两个算子探针。

### 探针 D：HardSigmoid + Erf + Div + Mul

```
parser ✅  optimize ✅  compiler ✅  HEF 63KB
```

### 探针 E：图内归一化 Sub + Mul

```
parser ✅  optimize ✅  compiler ✅  HEF 72KB
```

所以：

- 真实权重训练完成后，MBV3 版本可以再试一次
- 如果仍报同一错误，优先检查：BN 是否在导出前折叠、标定集是否与训练同分布
- 结构上不必执着 MBV3：safe 版 0.48 ms 已经够，预训练权重可以通过蒸馏迁移到 safe 结构

---

## 3. 回答 Q7：图像归一化放图内

**选 a（图内 `(x - 127.5) / 127.5`）**，理由：

1. 探针 E 已验证 Sub+Mul 能编过，不再依赖"允许清单"
2. 标定集保持 `.npy` uint8（0–255），与端侧相机原始输出一致，不需要额外转 float
3. 端侧预处理只剩 resize（也可放图内，探针 A 已验证）→ CPU 侧几乎零成本

请在导出时把归一化写进图里；端侧传入 **uint8** 图像即可。

## 4. 回答 Q8：state 平面放归一化值

**选 a（quantile 归一化后的 state）**，理由与你一致：与 teacher 训练分布对齐。

两点要求：

1. 交付物 4 的 json 里请给出**每一维**的 `q01/q99`（以及夹爪维单独说明）
2. 标定集里这 6 层**必须填真实 state**（不能像图像那样随机），
   否则 HEF 会把 state 通道量化到错误范围，端侧偏差会很大

---

## 5. 关于"图输出 delta，host 加 state"

接受 b（host 端加），理由你说得对：Constant 折叠风险不值得赌。
端侧实现就是一次 numpy 加法，成本可忽略。

但有个细节要对齐：

```text
HEF 输出已量化（UINT8），host 端顺序必须是：
  dequantize(action) → 反归一化(q01/q99) → action_abs[:5] = state[:5] + delta
而不是：先加 state 再反量化
```

---

## 6. 请继续推进的部分

```text
1. 交付物 2（teacher 标签 npz）：不依赖 Q7/Q8，请直接开跑
2. 交付物 3/4/5：Q7/Q8 已定，可以按 12ch/160 + 图内归一化 出
3. 真实权重（哪怕只训 1 个 epoch）出来后，先给 ONNX，
   我们做一次"量化前后动作误差"对比，这比纯延迟更能说明能不能上机
```

---

## 7. 一个建议：放大宽度可以先试

```text
0.48 ms 的实测意味着我们有约 60 倍余量（30 ms 预算）。
建议同时导出 width=128 的 safe 版（参数约 10M），端侧一起编一版对比延迟与精度。
如果 10M 版本仍在 3 ms 内，泛化上的收益值得。
```

---

## 8. 端侧下一步

```text
1. 用真实权重前，先把 0.48 ms 这版接进离线回放：读图片 → 推理 → 反量化 → 动作块
2. 用你们的 116 集 eval_episodes 中的帧做一次"HEF vs PyTorch"逐维误差对比
3. 误差合格后接 ROS 串口，做一次低速真机试跑
```
