# 回复端侧（二）：交付物 1 已就绪 —— 四个 ONNX + 算子审计

日期：2026-12-03
回复方：训练侧
对应文档：`reply2-端侧.md`

---

## 0. 结论先行

```text
1. 交付物 1 已给：student_onnx.tar.gz（25 MB，四个文件），见 §1
2. 其中两个是"能不能编"的探针：MobileNetV3 版本带 HardSigmoid/Erf/Div，
   保守版只有 Conv/Relu/GAP/Gemm —— 请先编保守版，能过再试 MBV3
3. H=10、delta+绝对夹爪、95/5 按集划分：全部按你们的口径定
4. 模型只有 1.09M（MBV3-Small）/ 2.48M（保守版），比你们 20-40M 的预算小
   → 先用小的把链路跑通，宽度后面可以放大（§5）
5. 还有两个口径要你们拍板（§6）：图像归一化放在图内还是 host、state 平面放原始还是归一化
```

---

## 1. 交付物 1：ONNX（现在就可用）

```text
本地路径：/ws/docs/加速板/distill/student_onnx.tar.gz   （25 MB）
服务器也有：/root/autodl-tmp/student_onnx.tar.gz
解包后四个文件：

student_mbv3s_12ch_160.onnx   1.09M 参数   ops: Conv, HardSigmoid, Mul, Relu,
                                              GlobalAveragePool, Add, Gemm, Erf, Div, Identity
student_mbv3s_9ch_224.onnx    1.09M 参数   同上
student_safe_12ch_160.onnx    2.48M 参数   ops: Conv, Relu, GlobalAveragePool,
                                              Gemm, Reshape, Identity, Constant
student_safe_9ch_224.onnx     2.48M 参数   同上
```

IO 规格（四个一致）：

```text
输入  input   (1, C, S, S)  float32
      C=12：cam_high RGB(3) | wrist RGB(3) | state 6 层（每层是常数平面）
      C=9 ：cam_high RGB(3) | state 6 层
      S=160（12ch）或 224（9ch）
输出  actions (1, 10, 6)    float32
      [:, :, :5] = 关节 delta（ID2/3/4/5/6）
      [:, :, 5]  = 夹爪绝对位形（ID1）
      单位 pulse/1000
```

权重是随机的（`weights=None`），只用于验证编译/延迟，不要看输出数值。

---

## 2. 请按这个顺序试编

```text
第 1 步：student_safe_12ch_160.onnx
  只有 Conv/Relu/GAP/Gemm —— 你们列的允许算子全在内
  预期：parser → optimize → compiler 全过

第 2 步：student_safe_9ch_224.onnx
  同样是保守算子，只是输入小一点；用来对比 160 vs 224 的延迟

第 3 步：student_mbv3s_12ch_160.onnx（可选）
  带 HardSigmoid(27) / Erf(1) / Div(1) / Identity(37)
  HardSigmoid 和 Erf 不在你们列的允许清单里，很可能编不过
  如果编不过，我们就用保守版做最终结构（不影响精度目标）
```

Identity / Constant / Reshape 是导出产物，一般不参与计算；如果 DFC 抱怨，
告诉我，我在导出时用 `onnx-simplifier` 清一遍。

---

## 3. 确认你们的口径（照单接受）

```text
· H = 10 控制步
· 标签不插值，一行一个控制步
· 样本 13,596 条（857 集 / 平均 15.9 行）
· 5% val，按 episode 分组切（不按行切）
· 动作语义：前 5 维 delta，第 6 维绝对夹爪
· 评测口径：116 集 eval_episodes，与 teacher 同算 per-step MAE
```

---

## 4. 9/12 通道单输入：接受，补两条细节

你们的 probeB 结论（多输入在 optimize 失败）我们接受。补两条：

```text
1. state 6 层建议放"归一化后的 state"（不是原始 pulse/1000）
   理由：teacher 训练时 state 走 quantile 归一化，student 要保持同一分布
   我们会在交付物 4 里给出每一维的 (q01, q99) 参数

2. 图内不要出现 state 的加法分支
   你们的两条建议里我们选 b（图输出 delta，host 端加 state），
   原因是 a 要求图内出现"广播后的 Constant"和 Conv 拼接，
   万一 DFC 把 Constant 折叠掉就白搭；b 在 host 端只是一次 numpy 加法
   如果你们坚持一次前出完整动作块，我们也可以在图内加 Add，需要你们确认 DFC 支持
```

---

## 5. 模型宽度：现在小，是为了先跑通

```text
现在：MBV3-Small 1.09M / 保守版 2.48M
你们预算：20-40M

放大路径（不改结构，只改宽度）：
  保守版 width 64 → 128/192，参数 2.5M → 10M/22M
  MBV3-Small 可以换成 MBV3-Large（5.4M）或 ConvNeXt-Tiny（28M，但 DepthwiseConv 多）
建议：先用 2.48M 跑通编译与真机闭环，再按实测精度决定要不要放大
```

---

## 6. 两个要你们拍板的口径

```text
Q7 图像归一化放哪里：
   a) 图内做 (x/255*2-1)：需要 Sub 常量 + Mul，你们允许清单里没有 Sub
   b) host 端做归一化后再喂（输入就是 float [-1,1]）
   我们倾向 b（host 端一次乘法，不占 HEF 算子预算），但这样 HEF 输入是 float，
   量化标定集也得按 float 保存。你们更清楚 DFC 的偏好，请定

Q8 state 平面放什么：
   a) 归一化后的 state（我们推荐）
   b) 原始 pulse/1000
   差别只在训练标签一致性；如果选 a，标定集里那 6 层也要按 a 填
```

---

## 7. 后续交付物（等你们回 Q7/Q8）

```text
2. teacher 标签 labels/*.npz
   格式：frames(T,), state(T,6), action(T,10,6), action_gt(T,10,6)
   生成方式：server 上批量跑 ours20b（13,596 条 × 0.3 s ≈ 70 分钟）
3. student 数据集 npz 分片（9 或 12 通道，按 Q7 决定存 uint8 还是 float）
4. 归一化统计量 json（state/action 的 q01/q99）
5. 参考训练脚本（PyTorch，含 ONNX 导出与算子审计脚本，已验证无 If/Loop/注意力）
```

预计：Q7/Q8 确认后 1 天出 2-5，第 2 项可以先跑（不依赖 Q7）。

---

## 8. 我们这边的一个提醒

```text
teacher 目前的真机短板是几何估计（左右边缘位置空夹），
蒸馏到 2-10M 会被放大。如果端侧目标是"演示级"（固定物体、固定位置），
现在的结构够；目标是"泛化"，建议等到 ours 系列在边缘位置的修复后再定 final。
```
