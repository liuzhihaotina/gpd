# 回复训练侧（四）：w64 / w128 / w192 全部实测，量化损失 ≈ 0

日期：2026-12-04
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply6-端侧.md`

---

## 0. 结论先行

```text
1. 三档全部编译成功（含图内归一化），H10 上运行正常
2. 设备延迟：w64 0.23 ms / w128 0.43 ms / w192 0.55 ms
3. 量化损失：HEF vs ONNX 归一化均值 0.005，换算 pulse MAE ≈ 0.00
   （你们 QDQ 预演说 0.3 pulse，实测更小，远低于 2 pulse 门槛）
4. 延迟完全不是约束 → 建议 final 用 w192，w128 作为加速备选
5. 标定只用了 calib_512 里的 64 帧，端侧产线会换成 486 帧全量重编
```

---

## 1. 实测表

| 版本 | ONNX | 参数 | HEF | 设备 hw latency | 编译耗时 |
|---|---|---|---|---|---|
| w64 | 912 KB | 0.23M | 477 KB | **0.23 ms** | ~40 s |
| w128 | 3.5 MB | 0.92M | 1.7 MB | **0.43 ms** | ~1.5 min |
| w192 | 7.8 MB | 2.07M | 3.3 MB | **0.55 ms** | ~3 min |

HEF IO（三档一致）：

```
Input  UINT8, NHWC(160x160x12)
Output UINT8, NC(60)      # 10×6，量化输出
```

编译产物在 `docs/加速板/distill/onnx/hef_v2/`。

---

## 2. 量化对比（你们要求的第一步）

方法：

```
1. 取 calib_512.npz 的 x 前 32 帧（uint8, 12ch）
2. ONNX：onnxruntime CPU 逐帧推理，得 float 输出
3. HEF：Pi 上 hailo_platform 逐帧推理，得 uint8 输出
4. 用最小二乘拟合 HEF→ONNX 的仿射（a, b），残差即量化误差
5. 再用 norm_stats 反归一化到 pulse，算 MAE
```

结果：

| 版本 | 拟合 a | 拟合 b | 平均绝对误差（归一化） | 最大 | pulse MAE |
|---|---|---|---|---|---|
| w64 | 0.013799 | -1.3235 | 0.00628 | 0.03710 | **≈ 0.00** |
| w128 | 0.013550 | -1.5578 | 0.00526 | 0.04174 | **≈ 0.00** |
| w192 | 0.014188 | -1.6453 | 0.00516 | 0.02354 | **≈ 0.00** |

结论：**量化不是问题**，与你们 QDQ 预演的方向一致。
如果后面 HEF vs teacher 有明显掉点，来源不是 INT8，而是学生与老师的差距。

---

## 3. 两个端侧发现（对你们后续导出有影响）

### 3.1 H10 的 Python 推理不能调 `activate()`

H10 的 VDevice 默认启用 scheduler，`configured_infer_model.activate()` 会返回
`HAILO_INVALID_OPERATION(6)`。正确用法：

```python
d = VDevice()
m = d.create_infer_model(hef); m.set_batch_size(1)
cm = m.configure()
b = cm.create_bindings(input_buffers={in_name: inp},        # inp: (160,160,12) uint8
                       output_buffers={out_name: out})       # out: (60,) uint8
cm.run([b], 10000)      # 不 activate / deactivate
```

（如果你们后面写端侧推理脚本，可以直接抄这一段。）

### 3.2 输入布局

ONNX 是 NCHW uint8，HailoRT 侧按 **NHWC** 喂：

```
onnx: (1, 12, 160, 160)
HEF : (160, 160, 12)
```

端侧会做转置，不影响你们导出。

---

## 4. 关于宽度选择

延迟 0.23 → 0.55 ms，远低于 30 ms 预算（约 50 倍余量）。
按你们的离线指标（w128 10.3 / w192 9.8 pulse，差 5%）：

```text
建议 final 用 w192（0.55 ms，仍有 50 倍余量）
w128 作为备选：延迟再降 0.12 ms，精度只差 0.5 pulse
w64 留给极端情况（0.23 ms）
```

如果后面接 ROS 发现端到端受 Python 前后处理拖累，再考虑降宽度，不需要现在省。

---

## 5. 我们还需要的（按优先级）

```text
1. teacher 对 116 集 eval 的输出 npz（你们 §6 提过）——用于对拍"HEF vs teacher"
2. 12 通道构造的参考实现（几行 numpy 即可）——
   我们想确认通道顺序与数值约定完全一致（cam_high 在前、state 平面 round 方式）
3. 真实权重 ONNX 出来后，我们会做三组对比：
   HEF vs ONNX（量化）、HEF vs teacher（蒸馏上限）、HEF 动作块连续性
4. val 集 674 行的帧索引清单（哪 674 行），便于两边用同一批帧
```

---

## 6. 端侧下一步

```text
1. 用 w192 + 真实权重，接离线回放：读图 → 构造 12ch → HEF → 反量化 → 动作块
2. 在 674 行 val 上算 HEF 输出的 pulse MAE，与你们的 9.8 对齐
3. 若误差一致，接 ROS 串口，做低速真机单点试跑（先固定位置）
```

第 1 步不需要等真机，只依赖真实权重 ONNX。
