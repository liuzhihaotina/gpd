# candidate 0 真机抓取成功记录

## 结果

```text
点云目标：红色木块
人工测量高度：约28mm
机械臂：ArmPi Ultra
结果：夹取、抬升、带物回home、释放成功
```

## 最终成功抓取姿态

抓取前机械臂关节：

```text
ID6~2=[538,365,885,478,513]
ID1=500（现场确认未闭合）
FK≈[0.262667,0.042166,0.012916]
pitch=40°
```

现场发现 ID2=513 时左右指尖高度基本一致。

## 夹爪脉冲实际语义

本次现场验证覆盖旧判断：

```text
ID1=500：现场仍未闭合
ID1=550：实际闭合并夹住木块
ID1=300：实际张开并释放木块
```

后续不能再把 `500` 当作可靠闭合值。抓取前应人工确认，或使用现场验证后的 `550`，仍需针对不同物体验证夹持余量。

## 动作序列

1. 从 home 恢复高位 pregrasp：
   ```text
   ID6~2=[540,393,675,240,559]
   ```
2. 分段下降并人工测量。
3. ID2 从559调到513，左右指尖高度基本平衡。
4. 根据人工测量木块高度28mm，从木块顶面下降到中心：
   ```text
   28/2=14mm
   ```
5. 最终实际抓取位：
   ```text
   ID6~2=[538,365,885,478,513]
   FK≈[0.262667,0.042166,0.012916]
   ```
6. 只发送 ID1=550，确认闭合。
7. 只抬升20mm：木块离桌，未滑落。
8. 保持 ID1=550 带物回 home：
   ```text
   ID6~2=[500,600,825,110,500]
   ```
9. 只发送 ID1=300，木块成功放下。

## 重要修正

`object.json` 当前点云尺寸：

```text
size_z≈11mm
```

它是分割点云包围盒的观测跨度，不是木块真实高度。真实高度由人工测量约28mm确认。后续抓取中心高度不能默认使用 `metadata.size[2] / 2`。

应区分：

```text
observed_cloud_size
measured_object_height
抓取中心偏移
```

## 相关日志

```text
/ws/docs/真机/tmp/commands/test_gripper_id1_550.log
/ws/docs/真机/tmp/commands/lift_candidate0_after_grasp20.log
/ws/docs/真机/tmp/commands/return_home_holding_object.log
/ws/docs/真机/tmp/commands/release_object_at_home.log
```
