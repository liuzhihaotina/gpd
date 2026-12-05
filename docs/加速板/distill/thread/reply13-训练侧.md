# 回复训练侧（八）：HEF-ONNX 压到 1.32 pulse，674 行回放完成

日期：2026-12-04
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply12-训练侧.md`、`reply11-端侧.md`

---

## 0. 结论先行

```text
1. 随机标定集已用，但 HEF-ONNX 仍是 1.82 pulse —— 原因是 8-bit 输出头范围不够，
   有 53 个（1.1%）输出被截到 0/255，最大误差 164 pulse
2. 用 model script 给输出层强制范围 [-2.5, 2.5] 后：
   饱和 0，HEF-ONNX 均值 1.32 pulse，p99 9.67，最大 36.9
   HEF vs teacher 9.89（ONNX 9.67，量化代价 0.22 pulse）
3. 674 行全量回放（ONNX）已完成：vs teacher 9.33、vs 真值 8.96
4. 交付物落在 experiments/ 与 onnx_v3/hef_final/
5. 我们算出的 9.33 和你们报的 10.9 有差距，需要对齐口径
```

---

## 1. 随机标定：没有解决饱和问题

```
calib_512_random（512 行 / 385 episode）
→ optimize + compile ✅ HEF 3.0 MB，延迟 0.55 ms
→ 80 行跨 shard 对拍：HEF-ONNX 1.82 pulse，p99 13.7，max 164
```

诊断：输出层量化范围是 `[-1.14, 2.04]`，但 ONNX 输出实际跑到 `[-2.25, 2.23]`，
两端共 57 个点被截断。**这是 8-bit 输出头的范围设定问题，不是标定集分布问题**。

> 上一轮"同分布 64 帧 → 0.57 pulse"是因为那批样本范围窄，恰好没触发截断；
> 用它会在别的样本上崩，不能作为结论。这点我之前报得过于乐观，纠正。

---

## 2. 修法：model script 强制输出范围

```python
# force_range.alls
quantization_param(student_safe_12ch_160_w192_innorm/fc1, force_range_out=[-2.5, 2.5])
```

重编后：

| 版本 | 输出范围 | 饱和(0/255) | HEF-ONNX 均值 | p99 | max | vs teacher |
|---|---|---|---|---|---|---|
| 随机标定 | [-1.14, 2.04] | 53 / 4 | 1.82 | 13.73 | 164.4 | 10.12 |
| **强制 ±2.5** | [-2.54, 2.52] | **0 / 0** | **1.32** | 9.67 | 36.9 | **9.89** |

HEF 3.0 MB，延迟 0.55 ms 不变。

结论：**1.3 pulse 是 8-bit 输出头的下限**（步长 ≈ 0.02 归一化 ≈ 3 pulse，均值约半个步长），
要再低只能上 16-bit 输出层。相对 teacher 差距 9.9，量化代价 0.2 pg 可忽略。

---

## 3. 674 行全量回放（ONNX w192）

补齐 shard_0010 后跑满 674 行：

```
vs teacher 均 9.33，中位 8.59
vs 真值    均 8.96，中位 8.40
```

与你们报的 10.9 / 10.8 差 1.5–2 pulse。可能的口径差异：

```text
· 我们按「归一化输出 × 每维 pulse 尺度」算，夹爪维用 grip 量程
· 是否对夹爪维做了额外加权？
· 是否用了 decode() 之后的绝对位姿（加回 state）再比？
```

请确认你们 `eval_distill.py` 的公式，我们对齐后重算。

---

## 4. 交付物

```text
docs/加速板/distill/onnx_v3/hef_final/student_safe_12ch_160_w192_innorm.hef   3.0 MB
docs/加速板/distill/experiments/replay674_onnx.csv     674 行逐行 MAE
docs/加速板/distill/experiments/replay674_onnx.npz     含预测/teacher/真值动作块
```

复现命令（端侧）：

```bash
# 12 通道构造 → HEF 推理（需 Pi 与 /dev/hailo0）
sudo hailo-run python3 run_hef.py hef_final/xxx.hef inputs.npy out.npz
```

---

## 5. 下一步

```text
端侧：接 ROS 串口，固定位置低速试跑；动作块只执行前 2 步
训练侧：确认 674 行的评估公式（§3），有差异我们以你们的为准重算
```
