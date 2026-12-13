# 全局图生图 Prompt（网页版用）

目标：介于「自绘施工图」（太细）与「纯概念图」（太简）之间 —— **每栏 4 个短标签 + 关键数字 + 3 条跨栏箭头**。

---

## A. 中文标注版（图片里出中文，可能有个别错字）

```
扁平化技术流程图，白色背景，16:9 横版，三个并排圆角面板，细线箭头。
左面板标题「采集」（暖橙）：下方四个圆角小色块，标签依次为「操作员摆物体」「采集脚本」
「机械臂 + 深度相机」「原始数据 40 集/任务」，块之间自上而下细箭头连接。
中间面板标题「训练」（琥珀）：四个色块「LeRobot 数据集」「合并旧 857 集」「SLA_base + LoRA」
「10k 步 ≈ 2.7h」，自上而下箭头连接。
右面板标题「推理」（蓝）：四个色块「指令 + 3 路图像」「策略服务 150ms」「6 道护栏」「真机执行」，
自上而下箭头连接。
一条细箭头从左面板底部指向中间面板顶部，另一条从中间面板指向右面板；底部一条红色虚线弧线
箭头从右面板回到左面板，旁标「失败回流」。
整体扁平矢量插画风格，柔和橙/琥珀/蓝三色，圆角矩形，无照片、无 3D、无水印。
文字只需上述短标签，不要额外长句或段落。
尺寸 1536×1024（或 16:9）。
```

## B. 英文标注版（出字更稳，推荐）

```
Flat vector technical infographic, 16:9, white background, three rounded panels in a row,
thin line arrows.
Panel 1 (warm orange), title "COLLECT": four stacked rounded boxes labelled
"operator places object", "collect script", "arm + depth camera", "raw episodes 40/task",
connected by short vertical arrows.
Panel 2 (amber), title "TRAIN": four boxes "LeRobot dataset", "merge 857 legacy",
"SLA_base + LoRA", "10k steps 2.7h".
Panel 3 (blue), title "INFER": four boxes "instruction + 3 views", "policy server 150ms",
"6 safety guards", "robot executes".
One arrow from panel 1 bottom to panel 2 top, another from panel 2 to panel 3; a dashed red
curved arrow at the bottom from panel 3 back to panel 1 labelled "failures".
Flat minimal vector style, soft pastel orange/amber/blue, rounded rectangles, no photos,
no 3D render, no watermark. Only the short labels above, no extra text or paragraphs.
Size 1536x1024 (or 16:9).
```

---

## 调参（按出图结果加减）

| 现象 | 改法 |
|---|---|
| 太简单（只有 3 个图标） | 强调「每个面板 4 个色块，块间有箭头」，并把数字（40/task、2.7h、150ms、6）写进去 |
| 太细（出现长句/段落） | 删掉解释性短语，只留 2–3 个词的标签；加一句「no extra text」 |
| 中文字错乱 | 换 B 版英文标签，或每块只留 2 个汉字 |
| 布局乱（箭头乱指） | 明确「panel 1 → 2 → 3 从左到右」，并写出「三个面板等宽、顶部标题带色带」 |
| 出现照片/3D | 加「flat vector only, no photorealistic, no 3D render」 |

## 为什么这样写
- 生图模型**只有 prompt 这一路控制**（模型、尺寸是另外两个参数），所以结构必须写死在 prompt 里：面板数、每栏块数、箭头方向、文字内容。
- 文字是最容易崩的部分：标签越短越稳；中文比英文更易错。
- 「4 块/栏」就是中间值：自绘图是 7 块/栏（含脚本名与文件路径），纯概念图是 1 图/栏。
