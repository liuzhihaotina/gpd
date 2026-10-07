
## 当前分层动作报告（离线，不执行）

### A. 已标定中心参考

```text
center_grasp_reference=[0.263343,0.045677,0.026297]
measured_height=28mm
pitch=40°
```

该点来自本次真机分段下降和视觉确认，**不是直接由 GPD candidate 2 原始点得到**。

### B. 中心参考上方安全候选

离线严格 IK 扫描确认以下 z 偏移可达：

```text
center + 10mm：target=[0.263343,0.045677,0.036297]
center + 20mm：target=[0.263343,0.045677,0.046297]
center + 30mm：target=[0.263343,0.045677,0.056297]
center + 50mm：target=[0.263343,0.045677,0.076297]
center + 80mm：target=[0.263343,0.045677,0.106297]
```

均测试：

```text
pitch=40°：严格 IK_OK
pitch=45°：严格 IK_OK
```

当前推荐离线 pregrasp：

```text
center + 80mm
pitch=40°
raw IK pulse=[541,398,702,261,502]
```

当前推荐离线 grasp：

```text
center
pitch=40°
raw IK pulse=[541,379,870,449,502]
```

### C. ID2 方向覆盖分开保存

```text
raw IK 的 ID2：502
candidate 2 GPD binormal 匹配：ID2≈440
旧成功真机抓取：ID2=513
```

三者不能混为一个默认值。

```text
raw IK pulse：用于位置/俯仰解
ID2 overlay：用于夹爪开口方向实验
```

应用 overlay 后，必须重新做 FK 位置检查；不能假设 ID2 改变绝对不影响 TCP 位置。

### D. candidate 2 原始目标仍不直接执行

```text
candidate 2 base target≈[0.262647,0.033376,0.048025]
```

与本次成功中心参考差异明显，且原始 candidate 点相对观测物体中心高约38.8mm。它仍是 GPD hand/TCP 参考点，不是已验证指尖接触中心。

因此当前不生成“candidate 2 自动真机动作脚本”。先使用已标定中心参考做离线复核，再决定是否需要新的手眼/TCP模型。

## 当前人工需求

无。当前仍只完成离线计算和报告，不需要移动机械臂。

## 下一阶段进入条件

只有用户明确确认现场安全，并确认木块仍在标记原位后，才允许做单阶段真机验证：

```text
home → 高位 pregrasp
```

之后每次只执行一个阶段，人工确认后再继续。禁止直接执行：

```text
grasp → close → lift → home → release
```
