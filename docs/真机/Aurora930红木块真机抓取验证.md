# Aurora930 红木块真机抓取验证

## 本次结果

2026-10 真机完成单块红木块抓取全流程：抓住、离桌、带物回 home、释放。只代表该木块、该摆放、该次标定状态下验证通过。

成功时关键状态：

```text
ArmPi：ID6~ID2 为5个臂关节；ID1为夹爪
pitch=40°
抓取前 ID6~ID2=[538,365,885,478,513]
ID1=550：本次成功夹住木块
抬升：20mm，木块离桌且未滑落
带物回home：ID6~ID2=[500,600,825,110,500]，ID1保持550
释放：ID1=300，木块落下
```

成功抓取实际 FK：

```text
[0.262667, 0.042166, 0.012916] m
```

## 现场标定结论

### ID1 夹爪脉冲

| ID1 pulse | 本次实测 |
|---:|---|
| 300 | 张开；home释放成功 |
| 500 | 实际仍未闭合 |
| 550 | 成功夹住约28mm高红木块 |

反馈脉冲只代表命令/舵机状态，不代表夹爪接触力。换物体和开口时须重新验证，禁止将550视为所有物体的通用值。

### ID2 开口方向

```text
ID2增大：俯视顺时针
ID2减小：俯视逆时针
```

抓取低位人工观察发现 ID2=559 时左右指尖存在高度差；ID2=513 时两指高度更接近，最终抓取成功。

### 木块尺寸与点云尺寸

人工量得物理木块高度约28mm，因此顶面到几何中心约14mm。

当次点云 metadata：

```text
observed cloud bbox ≈ [27.315, 25.034, 11.000] mm
manual physical height ≈ 28mm
```

`size[2]≈11mm` 是分割点云中的云团轴向跨度，不是物理高度。遮挡、滤波、相机坐标轴方向都会让它与物体真实高度不同。不可再用 `size[2]/2` 推导抓取中心。

## 参数化进展

`segment_object.py` metadata v2 区分：

```text
observed_cloud_size
measured_object_height
height_source
```

采集命令可输入人工高度，例如：

```bash
./aurora930_ros2_pcd_bridge/run_grasp.sh --object-height 0.028
```

`plan_measured_grasp_center.py` 当前只做离线计算：

```bash
python3 aurora930_ros2_pcd_bridge/plan_measured_grasp_center.py \
  --top-pose X Y Z --object-height 0.028
```

它输出 `z_center = z_top - height/2 + center_offset`，不调用 ROS、不移动机械臂。

**尚未完成**：top-pose 到真实指尖/接触中心的 TCP 偏移标定；因此规划工具输出不能直接用于真机。`--object-height` 目前只保存实测尺寸元数据，不自动改 GPD 姿态或触发抓取高度动作。

## 安全限制与后续

- 当前成功是单物体、单摆位、人工分段接近，不是通用自动抓取验证。
- 不要用点云 bbox Z 当作实物高度。
- 不要把 `ID1=550` 当作通用夹持力设置。
- 一键流程尚未整合可靠 TCP 高度模型、动态夹爪开口、分阶段确认；勿在未经审查前对新物体使用自动闭合/抬升/回 home。
- 下一步：用已知高度目标和桌面参考，独立测量 FK 工具点到指尖最低点/接触中心的偏移；至少重复测量3次，并记录 approach/pitch/ID2。之后在离线计算器做数值验证，再规划低速、可停止的真机小步验证。

## 日志

```text
docs/真机/tmp/commands/test_gripper_id1_550.log
docs/真机/tmp/commands/lift_candidate0_after_grasp20.log
docs/真机/tmp/commands/return_home_holding_object.log
docs/真机/tmp/commands/release_object_at_home.log
docs/真机/tmp/commands/move_candidate0_object_measured_center_down8_5.log
```

临时日志和脚本在 `docs/真机/tmp/`；该目录被 git 忽略，长期记录以本文和 `candidate0抓取成功记录.md` 为准。
