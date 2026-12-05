# reply6-端侧：w64 / w128 / w192 三档 ONNX + 标定集（2026-12-03）

三档都用同一份数据和同一个训练脚本训出来的，只改宽度，可直接对比。
文件都在 `/ws/docs/加速板/distill/onnx/`。

## 1. 交付物

| 文件 | 参数 | ONNX 大小 | 验证 loss | QDQ 后均值 MAE |
|---|---|---|---|---|
| `student_safe_12ch_160_w64_innorm.onnx` | 0.23 M | 0.93 MB | 0.0215 | 12.3 pulse |
| **`student_safe_12ch_160_w128_innorm.onnx`** | 0.92 M | 3.63 MB | 0.0190 | **10.3 pulse** |
| `student_safe_12ch_160_w192_innorm.onnx` | 2.07 M | 8.10 MB | 0.0190 | 9.8 pulse |

外加：

```
norm_stats.json   归一化系数（见第 3 节）
calib_512.npz     标定集 486 行（x 12ch uint8 + state_norm），你们 Q10 要的东西
```

建议 **w128**：w192 只再降 5%（9.8 vs 10.3），但算力 2.3×、HEF 体积 2.2×。

## 2. 输入输出契约（三档一致）

```
input   'images'    uint8   (1, 12, 160, 160)   原始 0-255，图内归一化 (x-127.5)/127.5
output  'actions'   float32 (1, 10, 6)          前 5 维 delta、第 6 维绝对夹爪
```

12 通道布局：

```
ch 0-2    cam_high RGB（外视角 D435i 彩色，缩到 160×160）
ch 3-5    wrist RGB（腕部相机，缩到 160×160）
ch 6-11   state 6 层平面，每层是常数，值 = round((state_norm + 1) * 127.5)
```

state 顺序固定为 `ID2, ID3, ID4, ID5, ID6, ID1`（与训练和 π0.5 一致）。

**注意**：这一版没有深度槽。深度在 12 通道里放不进去，且六臂真机实验已证明
深度对边缘抓取没有提升（深度有效率全为 0.90，失败是前向偏短而非深度缺失）。

## 3. norm_stats.json

```json
state   min 0.160 0.060 0.499 0.201 0.337 0.215
        max 0.847 0.274 0.859 0.595 0.654 0.624     (pulse/1000)
delta   min -0.147 -0.064 -0.271 -0.300 -0.087
        max  0.149  0.100  0.075  0.041  0.083     (pulse/1000)
grip    min 0.225   max 0.631                      (pulse/1000)
```

用法（与之前口头约定一致）：

```
state_norm = (s - min) / (max - min) * 2 - 1            → 填 ch 6-11
delta_abs  = (y + 1) / 2 * (delta_max - delta_min) + delta_min
grip_abs   = (y + 1) / 2 * (grip_max  - grip_min)  + grip_min
action_abs[:5] = state[:5] + delta_abs
```

## 4. 量化结论（先替你们试了一遍）

我在服务器上用 QDQ（权重 per-channel int8、激活 per-tensor int8，BN 已折进 conv）
模拟了 Hailo 的量化流程，激活范围用 486 帧标定集实测：

```
w128   QDQ - fp32     0.3 pulse（均值）    ← 量化本身几乎无损
       QDQ - teacher  10.3 pulse
       fp32 - teacher 10.3 pulse           ← 掉点全部来自"学生≠老师"，不是量化
       夹爪开合一致率  fp32 91.9% / QDQ 92.0%
```

**含义**：不需要为量化做额外补偿（QAT、通道缩放微调）；如果 HEF 上看到明显掉点，
那是编译器的层融合/激活范围问题，不是模型对量化敏感。

## 5. 精度上限参考（供你们判断 HEF 输出是否合理）

在 674 行验证集上，pulse MAE（越小越好）：

```
              ID2   ID3   ID4   ID5   ID6   ID1    均值
student-demo  8.4   7.0  12.2  10.8   3.5  22.1   10.7    ← w128 学生 vs 示范
teacher-demo  6.6   8.0  15.2  14.1   3.3  28.4   12.6    ← 老师 vs 示范
```

学生离示范比老师还近（回归会平滑采样噪声），这是蒸馏的正常结果。

## 6. 建议的验证顺序

```
1. w64 → HEF，确认 0.5 ms 级延迟还在（结构比上一版小 10 倍，应该更快）
2. 同一帧上跑 w64/w128/w192 的 HEF，比三者的动作差异（应 ≈ 1-2 pulse）
3. 拿 calib_512.npz 里的帧，比 HEF vs ONNX（量化损失，期望 < 1 pulse）
4. 再比 HEF vs teacher（期望 ≈ 10 pulse 量级，和上面的 QDQ 数字一致）
```

第 3 步若超过 2 pulse，请把该层的激活范围发我，我重标定。
