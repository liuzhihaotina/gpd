# RGB-D 感知阶段1实施记录

## 已完成代码

### 红木块RGB-D定位器

```text
/ws/docs/真机/tmp/scripts/estimate_red_object_center.py
```

主要改动：

```text
RGB像素只使用RGB内参
RGB畸变迭代去畸变
registered cloud按align_mode=true同像素投影
不额外应用depth->RGB设备TF
RGB红色轮廓质心求水平中心
RGB轮廓PCA求长轴方向
RANSAC桌面平面
稀疏顶面点求高度
实测28mm求物体中心
输出位置/方向/抓取三级质量门控
```

兼容旧字段：

```json
estimated_physical_center_m
```

新增核心字段：

```json
frames
rgb
 depth
table
pose
quality
```

### 相机系到base系转换器

```text
/ws/docs/真机/tmp/commands/perception_to_base.py
```

输入：

```text
red-object-pose-v2 JSON
hand2cam_tf_matrix
home endpoint pose
```

输出：

```json
center_base_m
axis_base
object_yaw_base_deg
frame_verified
unverified
```

转换严格要求：

```text
报告geometry frame必须等于expected camera frame
默认expected=depth_camera_link
```

frame不一致时拒绝，不自动猜测TF。

### 感知接规划器桥接

```text
/ws/docs/真机/tmp/commands/plan_perceived_grasp.py
```

当前V1只接受已验证木块方向：

```text
需要显式--reference-yaw-deg
方向按180°对称比较
非参考方向拒绝
```

桥接器不发布舵机命令。

---

## 历史新位置离线回归

输入：

```text
PCD：aurora930_1791375733_092000000_raw.pcd
RGB：aurora930_1791375733_092000000.png
```

单帧RGB-D结果：

```text
red pixels≈6843
有效红区云点=166
顶面高度中位数≈29.34mm
桌面RMS≈0.93mm
```

转换到base：

```text
center_base≈[209.70,-31.68,62.01]mm
```

该帧对应移动前后同类红木块，网格/成功位置物理参考约：

```text
[205.43,-33.83]mm
```

XY差：

```text
≈4.8mm
```

阶段1判断：

```text
中心误差进入临时<=5mm范围
但仍只有单帧验证
不能直接自动抓取
```

相对旧帧的感知base位移：

```text
[-34.49,-51.72,-0.18]mm
```

Z变化接近0，符合物体在同一桌面移动。

---

## 当前重要限制

### 1. 方向还未独立验证

不能把当前图像自身估计的yaw当作真值再比较自身。

必须提供：

```text
网格纸上木块长轴真值
或已知方向标定板
```

下一步在离线验证中加入：

```bash
--reference-yaw-deg <物理测量方向>
```

### 2. 单帧深度稀疏

当前：

```text
红区有效深度约2.4%
```

虽然顶面高度稳定，但不能依赖单帧。

需要连续5~10帧：

```text
中心中位数
方向圆周中位数
中心MAD/std
顶面高度MAD
```

### 3. 仍未验证在线当前home采集

当前回归使用历史保存数据。下一步要在机械臂home、木块静止时：

```text
连续读取RGB/depth/cloud
只输出感知JSON
不移动机械臂
```

---

## 阶段2：多帧感知器

新增脚本计划：

```text
/ws/docs/真机/tmp/commands/sample_online_red_object_pose.py
```

功能：

```text
订阅RGB
订阅registered cloud/depth
按时间戳配对
连续采样N=10帧
每帧运行红块定位
中位数融合center
圆周统计yaw
统计top height
输出quality
```

时间门控：

```text
RGB/cloud receipt gap <=80ms
```

质量门控：

```text
有效帧>=5
center MAD<=3mm
height MAD<=3mm
yaw circular MAD<=3°
至少一半帧top_points>=30
```

失败输出：

```text
confidence=false
不调用规划器
不运动机械臂
```

---

## 阶段3：感知到规划器只读回归

输入：

```text
多帧center_base_m
多帧object_yaw_base_deg
object_height=28mm
```

调用：

```text
plan_perceived_grasp.py
```

规划器自动：

```text
ID2
ID2 TCP偏心
pitch候选
high/near/grasp/lift
严格IK
关节裕量
指尖高差门控
```

验收：

```text
center_base与网格真值XY中位误差<=5mm
方向误差<=5°
自动计划best存在
D类高度高差风险自动拒绝
C/E类计划允许
```

---

## 阶段4：真机接入顺序

### 4.1 只读在线

机械臂保持：

```text
home
ID1=300
```

只打印：

```text
center_base
方向
质量
推荐pitch
ID2
```

不发布舵机。

### 4.2 高位执行

在线计划通过后只执行：

```text
home→high
```

重新感知验证：

```text
中心未跳变
方向未跳变
目标仍在可达范围
```

不下降、不闭合。

### 4.3 完整执行

只有高位复核通过：

```text
high→near
near重新感知
near→grasp
闭合550
lift20
```

每阶段有状态检查和停止条件。

---

## 禁止事项

```text
不使用GPD hand原点作为夹爪中心
不使用稀疏点云簇质心作为物体中心
不在frame mismatch时猜TF
不把单帧结果直接真机抓取
不把E历史成功与新规划器pulse差异混淆
不把D的22mm高度差容错当标准安全策略
不把人工右移/左移补偿写成永久OFFSET
```

## 当前状态

```text
机械臂home
夹爪张开
相机标准参数
规划器回归：C允许、D拒绝、E允许
阶段1单帧历史数据中心误差≈4.8mm
```

下一步唯一代码任务：

```text
实现10帧在线RGB-D红木块采样器
```
