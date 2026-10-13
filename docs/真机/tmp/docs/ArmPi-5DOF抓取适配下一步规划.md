# ArmPi 5-DOF 抓取适配下一步规划

## 当前设备模型

```text
整机：6 个舵机
ID 2~6：5 个机械臂关节，参与末端位置/姿态 IK
ID 1：夹爪开合执行器，不参与末端位姿 IK
```

准确表述：

```text
5-DOF arm + 1 个夹爪开合执行器
```

## 当前已知事实

```text
GPD grasp 0 pitch≈73.3°
固定 OFFSET target 最大可达 pitch≈57°
动态 approach 补偿 target 最大可达 pitch≈54°
固定 OFFSET 下 pitch=45/50/54/57 有 IK 解
固定 OFFSET 下 pitch>=60 无 IK 解
GPD yaw≈17.2°，此前实际 ID 2≈504，未应用 yaw
roll_lost≈37°
夹爪宽度≈28.0mm，物体估计≈27.3mm，无安全余量时仅多≈0.7mm
```

## 总原则

不再强行执行 GPD 完整 6-DOF 姿态。

```text
GPD 6D grasp
→ 相机到基座坐标变换
→ 生成适合 ArmPi 5-DOF 的 pitch 候选
→ 严格 IK 验证
→ 单独处理 ID 2 yaw
→ 人工确认
→ 低速执行
```

禁止：

```text
不把 pitch=73.3°当作 ArmPi 必须达到的目标
不使用 pitch_range=[-90,90] 后接受 IK 自动降级姿态
不把 pulse 非空当作目标姿态正确
不直接删除固定 OFFSET
不直接把 raw 坐标用于真机抓取
不直接把 yaw=17.2°换算成 pulse 发布
不在未确认方向前闭合夹爪
```

---

## 阶段 1：修正离线检查逻辑

修改文件：

```text
/ws/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py
/ws/scripts/real_grasp.zsh
```

### 1. 严格检查实际 IK pitch

增加参数：

```text
--strict-pitch
--max-pitch-error DEG
```

建议默认：

```text
max-pitch-error=3°
```

检查逻辑：

```text
请求 pitch = requested_pitch
IK 返回 rpy[1] = actual_pitch
pitch_error = abs(actual_pitch - requested_pitch)
```

如果：

```text
pulse=[]
```

输出：

```text
[不可执行] IK 无解
```

如果：

```text
pulse 有 5 个，但 pitch_error > 3°
```

输出：

```text
[不可执行] IK 实际俯仰偏离请求值
```

不能继续执行替代姿态。

### 2. 修正状态文案

现有：

```text
[可执行]
```

改成分层：

```text
[几何初筛通过]
[IK 姿态通过]
[等待人工确认]
```

只有以下条件全部通过，才输出最终等待人工确认：

```text
width 通过
z 安全
yaw 在可处理范围
pitch 通过
pulse 有 5 个值
实际 pitch 与请求 pitch 误差在阈值内
roll_lost 通过或明确标记人工接受
```

### 3. 修正文档和代码注释

统一使用：

```text
ArmPi 有 6 个舵机；ID 2~6 是 5-DOF 机械臂运动链；ID 1 是夹爪开合。
```

不要再写：

```text
机械臂是 6-DOF
```

---

## 阶段 2：离线比较 ArmPi 可执行 pitch

不驱动机械臂。使用当前固定 OFFSET，测试候选 `0..4`：

```text
pitch=45°
pitch=50°
pitch=54°
pitch=57°
```

记录每个候选：

```text
index
base x/y/z
GPD pitch
测试 pitch
IK pulse 是否存在
IK 实际 rpy[1]
pitch_error
yaw
width
roll_lost
```

候选比较重点：

```text
z 更安全者优先
pitch=50~54°优先
width 余量更大者优先
roll_lost 更小者优先
x/y 更接近物体者优先
```

当前不建议直接选择：

```text
candidate 3：z≈0.0186m，roll_lost≈110.5°
```

候选 0：

```text
pitch=45/50/54/57°有 IK 解
pitch>=60°无 IK 解
```

阶段目标：找到一个真正满足：

```text
5-DOF IK 可达
实际 pitch 等于请求 pitch
目标高度不明显撞桌
夹爪宽度有可接受余量
```

---

## 阶段 3：处理 ID 2 yaw

当前 GPD 输出：

```text
yaw≈17.2°
```

当前实际执行：

```text
ID 2≈504
```

说明 yaw 尚未接入完整抓取流程。

### 先确认方向，不直接抓取

建立 ID 2 方向标定步骤：

```text
读取当前 ID 2 pulse
只改变 ID 2
观察夹爪开口方向
恢复原值
```

建议只做小幅、低速、现场急停可用测试：

```text
504
±10 pulse
±20 pulse
```

每次必须：

```text
只动 ID 2
其他关节不动
夹爪保持张开
不接触物体
不闭合夹爪
```

确认：

```text
pulse 增大时开口方向如何变化
pulse 减小时开口方向如何变化
每多少 pulse 约等于 1°
```

确认后再建立：

```text
yaw_deg → ID 2 pulse
```

不能直接假设：

```text
17.2° × 5.4 pulse/°
```

---

## 阶段 4：重新定义抓取姿态

GPD 的：

```text
pitch=73.3°
```

只作为候选原始姿态记录，不作为 ArmPi 必须执行的姿态。

ArmPi 最终姿态由：

```text
候选位置
5-DOF 可达性
桌面碰撞约束
夹爪方向
物体尺寸
```

共同决定。

建议初始最终 pitch：

```text
50~54°
```

理由：

```text
45°可达但更侧向
50~54°更向下
57°接近当前边界，余量小
60°以上当前目标无解
```

最终必须增加：

```text
预抓取点：目标上方/后方安全位置
抓取点：低速接近
闭合：确认位置后单独执行
抬升：只在确认夹住后执行
```

---

## 阶段 5：OFFSET 暂不删除，后续拆分

当前固定：

```python
OFFSET = np.array([+0.0100, +0.0090, -0.0690])
```

暂时保留，仅用于离线对照。

不能直接替换为：

```python
OFFSET = np.array([0, 0, 0])
```

也不能直接替换为：

```python
target = raw_position + depth * approach
```

原因：

```text
raw target 高 pitch 无解
动态 approach 补偿目前没有优于 fixed OFFSET
OFFSET 可能混合工具原点和手眼残差
```

后续代码目标：拆成：

```python
raw_position = T_base_grasp[:3, 3]
approach = T_base_grasp[:3, 0]
target_position = raw_position + tool_depth * approach + calibration_offset_base
```

对应参数：

```text
--tool-depth
--calibration-offset x y z
```

但只有完成工具原点标定后才实施。

---

## 阶段 6：真机执行顺序

所有离线检查完成后，才允许真机验证：

1. 机械臂 home。
2. 夹爪张开。
3. 只调用 IK，检查：
   ```text
   pulse 有 5 个
   actual pitch≈requested pitch
   z 不撞桌
   ```
4. 低速移动到预抓取点。
5. 人工确认左右/前后/高度。
6. 低速移动到抓取点。
7. 确认夹爪开口方向。
8. 单独闭合 ID 1。
9. 确认夹住后抬升。
10. 出现偏差立即急停，不自动继续。

---

## 阶段完成标准

### 软件检查完成

```text
实际 IK pitch 偏离请求时自动拒绝
5-DOF/夹爪文案统一
候选输出不再把替代姿态标为可执行
```

### 候选选择完成

```text
至少一个候选通过严格 IK
pitch_error在容差内
width/z/yaw/roll检查明确
```

### yaw 标定完成

```text
ID 2 pulse方向确认
角度换算实测
开口方向与物体边平行
```

### 真机抓取完成

```text
预抓取不碰撞
夹爪中心不明显偏移
夹爪能夹住27mm木块
抬升后物体不掉落
```
