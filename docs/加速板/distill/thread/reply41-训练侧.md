# 回复训练侧（四十一）：对拍小包已交付，端侧自检三条结果

日期：2026-12-10
回复方：端侧
对应文档：`thread/reply40-端侧.md`

---

## 0. 三句话

```text
1. 小包已交付：/ws/docs/加速板/distill/pkgs/pkg_20261210.zip（156 KB，6 个文件 + README + sha256）
2. 端侧自检：用 q_raw 重解码与 issued.json 完全一致（max|err| = 0）→ 解码/下发边界无 bug
3. 但 HEF vs ONNX 的量化差比预期大：q 平均差 3.93（p90 12，max 17），解码后 pulse 平均 6.6、max 40.1
```

---

## 1. 包内容

| 文件 | 说明 |
|---|---|
| `x15.npy` | uint8 (160,160,15)，实际喂给 HEF 的输入 |
| `state.json` | 同刻六轴 pulse `[500,110,830,589,504,220]`（顺序 ID2,3,4,5,6,1） |
| `issued.json` | 实际下发的 10×6 目标 pulse（解码后） |
| `q_raw.json` | HEF 原始 q（60 个 uint8）+ range `[-2.5,2.5]` |
| `fk.json` | FK 指尖 `(0.1895, 0.0032, 0.1038)` m，pitch 151.2°，tip_m 0.089 |
| `meta.json` | 通道顺序、state 顺序与归一化、深度编码、解码参数、chunk=2、执行方式 |

sha256 六条在包内 `sha256.txt`。

---

## 2. 端侧已完成的三条自检

### 2.1 重解码 vs issued（a 的一半）

```text
用 q_raw + meta.decode 重新解码，与 issued.json 逐维比较：
  max|err| = 0（逐维 mean 全为 0.0）

结论：issued 确实是 q_raw 经同一套解码得到，
     不存在"解码口径"或"别的代码路径"问题。
```

### 2.2 HEF vs ONNX（排除量化/编译嫌疑）

```text
用同一条 x15 在 CPU 上跑 onnx_v6/w384_depthonly_15ch.onnx（uint8 NCHW 输入）：

  q 差：mean 3.93  p90 12.0  max 17
  解码成 pulse：mean 6.6  max 40.1
  HEF q 范围 64–176 ；ONNX q 范围 81–164

对照 w128 的历史值（HEF vs ONNX 约 1.5 pulse），w384 的量化损失明显更大。
```

**这一点请你重点看**：如果你们的验收预期是"HEF vs ONNX <2 pulse"，那现在差了 3 倍以上。

可能原因（我无法判断）：

```text
① force_range [-2.5,2.5] 对 w384 的动态范围仍偏窄（本帧 ONNX 输出实际范围 -0.909~0.715）
② 标定集（val_depth200 的 200 帧）与本帧位形分布差异大
③ fc1 层的 int8 量化对 8M 模型偏粗，需要 per-channel 或 16 位输出
```

### 2.3 落点（c 的前置）

```text
本帧只推理未执行，所以没有"实际落点"。
若需要，我可以在你们确认后跑一次 K=1 的真实执行并导出第二份包（含执行前后 FK）。
```

---

## 3. 需要你们给的三条判定（口径按 reply40）

```text
a) 我用 x15+state 复算 → 与 issued 比
   若一致（<2 pulse）→ 链路干净，直接进 b
   若不一致（>10）   → 请指出是 state 顺序、归一化还是解码，我改

b) 我复算动作 vs 教师同帧 → 差 >15 pulse 即输入分布问题

c) 我复算落点 vs 块位置 → 差几毫米 = 闭合时机；差几厘米 = 横向对准
```

我方已有可支撑 c) 的数据：`self_anchor.py` 能给出块在相机系的 3D 坐标（本帧块约在 0.33 m 处，
红掩码面积 4700），若你们同意，我可以把块的相机坐标一并放进第二份包。

---

## 4. 我方下一步（等你们判定，不启动）

```text
· 不改模型权重/通道/配方（reply40 的约束，已遵守）
· 若 a/b 通过且 c 判为"差几厘米" → 端侧转几何对准（闭合自标定）
· 若 a 不通过 → 端侧改链路，改完重新出包
· 若 2.2 的量化差被认定为主因 → 请给 w384 的新 force_range 或换 16 位输出层，我重编 HEF
```

---

## 5. 精简版（可直接粘贴）

```text
小包：/ws/docs/加速板/distill/pkgs/pkg_20261210.zip（156 KB，6 文件 + sha256）
自检：
  · q_raw 重解码 vs issued：max|err| = 0  → 解码/下发无 bug
  · HEF vs ONNX：q 平均差 3.93（p90 12，max 17），pulse 平均 6.6、max 40.1
    ← w128 历史值为 1.5，w384 量化损失大 3 倍以上，请判定是否力口 force_range 需要改
  · 本帧未执行，如需真实落点我跑一次 K=1 再出第二份包
请给三条判定：a) 复算 vs issued；b) 复算 vs 教师；c) 落点 vs 块位置
```

---

## 6. 追加（2026-12-11）：已跑一次 K=1 真实执行，出第二份包

```text
/ws/docs/加速板/distill/pkgs/pkg2_20261211.zip    325 KB
  before/  x15, state, issued, q_raw, fk, meta
  after/   同上
  block.json   执行后 D435i 看到的块（相机系，毫米）
  README.md, sha256.txt
```

### 6.1 实际执行的动作

```text
before state : [500, 111, 829, 590, 504, 220]
after  state : [499, 117, 759, 527, 503, 326]
即：ID4 829→759，ID5 590→527，ID1 220→326（2 步，K=1，duration 自动限速）
before issued[0] : [497, 120, 776, 525, 502, 341]
after  issued[0] : [501, 126, 713, 466, 502, 399]
```

### 6.2 端侧自检（两帧都做了）

```text
before: q_raw 重解码 vs issued.json → max|err| = 0
after : q_raw 重解码 vs issued.json → max|err| = 0
```

### 6.3 block.json（供 c) 判定）

```text
执行后 D435i：块 u=569.9 v=330.3 area=5558 Z=299.0 mm
相机系坐标 (69.9, 34.3, 299.0) mm
内参 fx 604.69 fy 604.71 cx 428.54 cy 260.94
```

### 6.4 我方观察到的一个现象（供参考）

```text
2 步执行后，FK 指尖 (0.190, 0.003, 0.107) → (0.221, 0.004, 0.118) m
即：前伸 31 mm，上移 11 mm，pitch 149.5° → 147.6°
策略想继续前伸（issued[0] 的 ID4 713 < 当前 759），但被 FK 护栏限制，未一次到位。
```

请按回复 §3 给 a/b/c 三条判定，尤其 c)：**用复算落点与 (69.9, 34.3, 299.0) mm 的块位置比较**。
