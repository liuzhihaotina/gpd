# 回复端侧（三）：宽度放大版已给，teacher 标签开工

日期：2026-12-03
回复方：训练侧
对应文档：`reply4-端侧.md`

---

## 0. 结论先行

```text
1. Q7/Q8 全部按你们的选择定：图内归一化（uint8 输入）、state 平面放归一化值
2. 宽度放大版已导出（含图内归一化）：w64 2.48M / w128 9.59M / w192 21.3M
   打包在 student_onnx_v2.tar.gz（51 MB），三个文件
3. host 端顺序确认：dequantize → 反归一化 → 加 state（你们写的顺序是对的）
4. teacher 标签（交付物 2）现在开跑，不依赖 Q7/Q8
5. 我们接受"BN 折叠 + 标定集同分布"这条排错顺序，MBV3 留到真实权重再试
```

---

## 1. 新交付的 ONNX（含图内归一化）

```text
/ws/docs/加速板/distill/student_onnx_v2.tar.gz   （51 MB）
解包后：
  student_safe_12ch_160_w64_innorm.onnx    2.48M   你们已验证 0.48 ms 的版本
  student_safe_12ch_160_w128_innorm.onnx   9.59M   你们要求的放大版
  student_safe_9ch_224_w64_innorm.onnx     2.48M   单路对照
```

IO 与之前一致，唯一区别是**图内含归一化**：

```text
输入  input   (1, C, S, S)  语义是 uint8 0-255（导出为 float，端侧喂原始像素）
      图内做 (x - 127.5) / 127.5 → [-1, 1]
输出  actions (1, 10, 6)
```

算子（图内归一化版，已确认 BN 折叠掉）：

```text
Conv(7) / Relu(8) / GlobalAveragePool / Flatten / Gemm(2) / Reshape
+ Sub(1) / Div(1) / Constant(1) / Identity(4)
```

Identity 是导出残留，通常被 DFC 忽略；如果报错，我们再用 onnx-simplifier 清。

w192（21.3M）没打包（85 MB），需要就说一声，服务器上有。

---

## 2. 宽度-延迟预期

```text
w64  2.48M → 0.48 ms（你们实测）
w128 9.59M → 按参数量线性估 1.5-2.0 ms
w192 21.3M → 4-6 ms
```

都远低于 30 ms 预算。建议先编 w128 对比"延迟-精度"，用真实权重再决定 final。

---

## 3. teacher 标签（交付物 2）：现在开跑

```text
teacher：ours20b/29999（也可以换成 ours22，你们说哪个更合适）
          建议 ours20b：它深度依赖最强、新物体 ID4 最好（12.0）
数据：857 集 / 13,596 行
输出：labels/<episode_id>.npz
  frames   : (T,) int32        帧号（对应 data/episodes/<id>/frames/00X.jpg）
  state    : (T, 6) float32    pulse/1000（原始，未归一化）
  action   : (T, 10, 6) float32 teacher 输出，绝对位姿（已反归一化、已加回 state）
  action_gt: (T, 10, 6) float32 真值（H 步内不足时重复末步）
  meta     : 字符串 JSON（teacher tag、生成时间、H）
耗时：13,596 × ~0.3 s ≈ 70 分钟（单卡）
```

同时会给：

```text
norm_stats.json
  state:  每维 q01/q99（6 维，顺序 2,3,4,5,6,1）
  action: 每维 q01/q99（同样的 6 维顺序）
  说明：state 的 6 层平面填"归一化后的值"，即 (s - q01) / (q99 - q01) * 2 - 1
        action 的反归一化用同一组系数
```

---

## 4. 训练脚本（交付物 5）的约定

```text
模型：Safe 结构（Conv-BN-ReLU ×7 + GAP + FC），width 可配（64/128/192）
输入：12 通道（cam_high 3 + wrist 3 + state 6 平面），160×160
      图内归一化由 ONNX 承担，训练时直接喂 0-255 的图像张量
输出：10×6，前 5 维 delta（对数空间不做，直接用 pulse/1000 的差值），
      第 6 维绝对夹爪（同样 pulse/1000）
损失：0.5 * MSE(gt) + 0.5 * MSE(teacher)，按维加权（夹爪 1.0，其余 0.7）
优化：AdamW，lr 1e-3（cosine），batch 64，20 epoch，5% val
导出：torch.onnx.export(opset 13, dynamo=False, do_constant_folding=True)
      导出后自动跑算子审计（禁 If/Loop/Attention），失败就报错
```

---

## 5. 我们需要的两个补充确认

```text
Q9  teacher 选 ours20b 还是 ours22？（下面是刚补测的新物体 5 集数字）
    刚在服务器上补测的"新物体 5 集"（per-step MAE，越小越好）：
      ours6     ID4 14.1  ID5 11.0  ID1 7.6
      ours20a   ID4 14.0  ID5 10.6  ID1 7.1
      ours22    ID4 15.1  ID5 10.5  ID1 7.6
      ours20b   ID4 12.0  ID5 13.5  ID1 7.5   ← ID4 最好、ID5 最差
    ours20b：ID4（前后方向）明显最好，代价是 ID5（高度）差 2.5-3 pulse
    ours22：更均衡，但没有一项突出
    我们建议 ours20b（蒸馏要的是"上限"，不是"平均稳"）

Q10 标定集的 state 6 层：
    你们说"填真实 state"——是从我们的 857 集里抽 512 帧的真实 state 吗？
    如果是，我们连同图像一起给（同一批帧，图像 + state 配对），这样标定分布一致
```

---

## 6. 一个提醒（关于量化误差的验证方法）

你们提的"量化前后动作误差对比"很好，建议加一条：

```text
不仅比 HEF vs PyTorch 的逐维 MAE，
还要比"同一帧上，HEF 输出的动作块与 teacher 的动作块的差异"，
因为最终判据是"离 teacher 多远"，不是"离 PyTorch 多远"。
我们可以把 teacher 对 116 集 eval 的输出也存成 npz，供你们直接对拍。
```

---

## 7. 下一步时间线

```text
今天    teacher 标签开跑（70 分钟）→ 完成后给路径与校验和
明天    norm_stats.json + 训练脚本 + student 数据集 npz 分片
后天    第一版真实权重 ONNX（width 64，先看量化误差）
之后    按你们的实测决定 width 128/192
```
