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

## 多点平面误差模型验证结果

修正C点现场坐标后：

```text
C正确真值：前130mm、左20mm
```

使用A、C2、E三点训练二维相似变换：

```text
scale≈1.07315
rotation≈-0.528°
translation≈[-55.57,+22.95]mm
```

D作为独立留出点：

```text
A误差≈1.47mm
C2误差≈0.54mm
E误差≈0.93mm
D留出误差≈3.18mm
```

全部达到临时<=5mm验收线。

报告：

```text
/ws/docs/真机/tmp/data/online_ace_fit_d_holdout_v1.json
```

结论：

```text
当前camera→base输出存在稳定的平面系统误差；
A/C2/E训练出的二维相似变换在D点留出验证通过；
该变换可作为感知平面纠正层候选，不覆盖hand2cam，不等同于重新手眼标定；
D原始感知误差约40mm，但相似变换后约3.18mm。
```

限制：

```text
只适用于当前桌面、相机姿态、home endpoint、28mm红木块和已验证工作区；
不能直接推广到其他桌面高度、相机姿态或物体高度；
C2方向yaw不稳定（yaw MAD≈3.34°），位置验证通过但方向暂不作为可靠真值。
```

## 当前状态

```text
机械臂home
夹爪张开
相机标准参数
在线多帧采样器已通过
RGB-D→base原始误差已被A/C2/E训练、D留出验证
```

## 平面纠正层已实现

拟合器：

```text
/ws/docs/真机/tmp/commands/fit_perception_plane_correction.py
```

数据集：

```text
/ws/docs/真机/tmp/data/perception_plane_calibration_points_v1.json
```

配置：

```text
/ws/docs/真机/tmp/data/perception_plane_correction_v1.json
```

模型：

```text
base_xy_corrected = scale * R * base_xy_raw + translation
scale≈1.07315
rotation≈-0.528°
translation≈[-55.57,+22.95]mm
```

验证：

```text
训练：A/C2/E
留出：D
D误差≈3.18mm
validation_accepted=true
```

`perception_to_base.py`现在支持：

```text
--plane-correction <validated JSON>
```

输出同时保留：

```text
center_base_raw_m
center_base_corrected_m
```

不覆盖hand2cam，不修改旧OFFSET。

## D点感知→规划只读验证

D纠正后中心：

```text
[166.24,113.10]mm
```

D网格真值：

```text
[165.43,116.17]mm
```

误差：

```text
≈3.18mm
```

位置纠正通过。

方向处理：

```text
方向视觉PCA只作诊断
木块方向由现场确认与A~E参考方向相同
方向自动化=false
```

D规划结果：

```text
严格IK可达
预计左右指高度差≈20.8mm
自动安全门控拒绝
```

这符合D点真机经验：位置能对，但pitch/ID2组合高度差过大，不应自动抓。

## 当前状态

```text
机械臂home
ID1=300
相机正常
平面纠正层通过D留出验证
D自动抓取被安全门控拒绝
无舵机命令发送
```

## 新版在线只读链验证

在线采样器新增home状态证据：

```text
/ws/docs/真机/tmp/commands/sample_online_red_object_pose.py
```

采样期间要求并记录：

```text
ID6~2=[500,600,825,110,500]
ID1=300
舵机反馈min=max，采样窗口无漂移
采样结束读取真实FK endpoint
servo_command_sent=false
```

新版C2报告：

```text
/ws/docs/真机/tmp/data/online_c2_pose_v2.json
```

结果：

```text
10/10帧有效
center MAD最大≈0.026mm
顶面高度MAD≈0.0038mm
yaw MAD≈0.31°
RGB/cloud header timestamp gap=0
```

新版C2 base报告：

```text
/ws/docs/真机/tmp/data/online_c2_base_v2.json
```

纠正后独立位置误差：

```text
约1.64mm
```

端点来源：

```text
input_report.arm_state captured FK
```

新版C2规划：

```text
strict IK全阶段可达
ID2≈620
指高差≈13.4mm
自动安全门控拒绝
```

端到端只读管线：

```text
/ws/docs/真机/tmp/commands/run_online_perception_plan_readonly.py
```

端到端C2产物：

```text
/ws/docs/真机/tmp/data/c2_pipeline_v1_summary.json
```

退出码3表示安全门控拒绝，不表示采样/转换失败：

```text
采样成功
base转换成功
strict IK存在
自动抓取计划不存在
high审阅清单未生成
servo_command_sent=false
```

## 当前安全边界

```text
平面纠正只绑定home相机endpoint；
high/near重新感知当前只能做目标存在和RGB稳定性诊断；
不能把home纠正模型直接用于high/near绝对base重定位。
```

历史A/E计划虽然strict IK和自动安全通过，但使用命令行home endpoint，不含同次采样真实FK证据；因此只能作为规划回归，不能生成high审阅清单。

## 当前状态

```text
机械臂home
ID1=300
新版C2在线采样完成
未发送舵机命令
C2自动抓取被指高差门控拒绝
```

下一步代码任务：

```text
建立独立的high视角目标存在/遮挡/推移诊断；
为high endpoint建立专用坐标验证，不复用home平面纠正；
只有新视角坐标验证通过后，才讨论high→near动作。
```
