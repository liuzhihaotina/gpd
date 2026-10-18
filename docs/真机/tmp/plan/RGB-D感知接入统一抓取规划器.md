# RGB-D 感知接入统一抓取规划器

## 目标

把当前人工输入：

```text
木块中心：向前/向左多少mm
木块方向：与C/D相同或不同
```

替换为：

```text
RGB-D自动检测木块
→ 输出相机系物体中心和方向
→ 转换到base系
→ 统一规划器选择pitch、ID2和TCP补偿
→ 严格IK
→ 高位/接近位/抓取位/抬升位分阶段执行
```

本规划不重新覆盖出厂机械臂标定，不创建单点通用OFFSET。

---

## 已确认的真机能力

### 机械臂与TCP

无感知网格实验已经验证：

```text
历史C抓取样本：当时记录为前130mm、右20mm，后确认摆放/方向标记有误；仅保留为历史机械能力记录，不再作为感知标定真值
修正C2真值：前130mm、左20mm；位置感知已验证，但当前指高差门控拒绝自动抓取
D点：前120mm、左80mm
E点：前175mm、右120mm
```

其中：

```text
历史C：当时自动XY/方向成功，但真值标记后来确认有误，不参与当前标定
修正C2：感知XY通过，预测指高差约13.4mm，自动门控拒绝
D：自动XY/方向成功，但ID2=698造成约22mm左右指高度差，需要容错策略
E：自动选择pitch=45°，无人工XY修正，成功夹取
```

成功说明：

```text
FK/IK执行准确
笛卡尔抬升准确
当前工作区TCP模型可用作初始模型
ID2变化会引入真实TCP中心偏心
pitch必须参与规划
```

### 当前夹爪参数

```text
ID1=300：张开
ID1=550：当前28mm红木块成功夹持
物体真实高度：28mm
物体中心相对顶面：约14mm
```

`ID1=550`不是所有物体通用值，仍需按物体重新验证。

### 当前相机状态

```text
threshold_size=110
align_mode=true
depth_correction=true
```

RGB/Depth：

```text
640×400
RGB frame=rgb_camera_link
Depth frame=depth_camera_link
```

RGB内参：

```text
fx=418.4249878
fy=419.2416687
cx=328.4870911
cy=183.3600006
```

Depth有效性现状：

```text
红色区域有效深度约8%
20帧融合约9.8%
有效深度主要是稳定局部顶面
```

因此不能要求点云提供完整木块表面。

---

## 感知输出接口

规划器不再接收GPD hand原点。感知模块输出统一对象：

```json
{
  "frame": "rgb_camera_link",
  "center_m": [x, y, z],
  "yaw_deg": 0.0,
  "size_m": [width, length, height],
  "top_z_m": 0.0,
  "table_plane": {
    "normal": [nx, ny, nz],
    "d": 0.0
  },
  "confidence": {
    "rgb_area": 0.0,
    "depth_valid_fraction": 0.0,
    "top_points": 0,
    "plane_residual_m": 0.0,
    "temporal_center_std_m": [0.0, 0.0, 0.0],
    "reprojection_error_px": 0.0
  },
  "source": "rgb_silhouette+registered_sparse_top_depth",
  "servo_command_sent": false
}
```

必须明确：

```text
center_m是物体几何中心，不是GPD hand中心
yaw_deg对非方形物体可表示木块方向，不是相机水平角的随意命名。立方体没有唯一长轴，必须改用明确选择的一组XY边方向；夹爪与边的平行/垂直关系必须由物理夹取确认，禁止默认推断。
```

---

## 阶段一：RGB目标检测

### 1. 红色分割

沿用当前红色阈值作为初始值：

```text
R>90
R>1.35G
R>1.35B
R-G>25
```

保留最大连通域。

输出：

```text
mask
面积
bbox
RGB质心
轮廓
```

质量门控：

```text
面积 >= 1000px
bbox宽高合理
轮廓连续
连续N帧面积和质心稳定
```

当前已知红块约6500px，可将初始面积下限设为2000px，再根据真实采集调整。

### 2. 方向估计

对红色轮廓使用：

```text
cv2.minAreaRect
或轮廓PCA
```

输出长轴方向。需处理180°等价：

```text
yaw和yaw+180°视为同一长轴
```

不要直接把图像x轴方向当夹爪ID2目标。

方向定义必须统一为：

```text
base水平面中，木块长轴相对base+x的角度
```

第一版方向策略：

```text
只接受现场/夹具明确确认与已验证A~E参考方向相同
视觉PCA yaw仅作诊断，不直接驱动ID2。立方体使用两组正交XY边作为候选，不固定靠近底座边。先筛方向误差、ID2范围、两指高度差，再优先选择相对规划参考腕位旋转最少的候选。历史“靠近底座边”只是一个成功案例，不是通用约束。
```

原因：当前木块轮廓接近方形，不同位置PCA长轴会交换约90°。

---

## 阶段二：RGB-D定位

### 1. 桌面平面

从点云/RGB-D深度中拟合桌面：

```text
RANSAC平面
阈值约6mm起步
法向朝向相机/向上统一
```

输出：

```text
n·p+d=0
```

必须检查：

```text
平面点数足够
平面残差达标
法向方向正确
```

### 2. 顶面深度

当前木块顶面只有局部有效点，不要求完整点云。

选择满足以下条件的有效点：

```text
投影落在RGB红色mask内
相对桌面高度接近物体高度28mm
多帧重复出现
深度中位数稳定
```

当前已知有效深度约176~178mm，但这个数值只属于当前相机/位置，不能写成固定目标深度。

输出：

```text
top_points
顶面深度中位数
顶面高度
顶面平面残差
```

门控：

```text
top_points >= 30：可进入候选
top_points 10~29：只做诊断，不执行
<10：拒绝
```

### 3. RGB质心射线与顶面求交

由于深度局部稀疏，水平中心采用RGB轮廓中心：

```text
(u,v)=红色轮廓质心
```

使用RGB内参反投影：

```text
ray_rgb=[(u-cx)/fx,(v-cy)/fy,1]
```

与估计的顶面平面求交，得到：

```text
P_top_camera
```

物体中心：

```text
P_center_camera=P_top_camera + n_camera*(28mm/2)
```

这里的法向方向必须通过已知桌面方向验证，禁止凭符号猜测。

当前离线脚本：

```text
/ws/docs/真机/tmp/scripts/estimate_red_object_center.py
```

该脚本当前使用Depth内参和点云投影逻辑，接入在线规划前必须改成：

```text
RGB像素使用RGB内参
对齐模式使用同像素/注册语义
明确点云frame
不额外重复应用设备RGB-depth TF
```

---

## 阶段三：RGB-D质量门控

自动抓取必须同时满足：

```text
RGB面积足够
RGB轮廓连续
深度有效点数足够
顶面高度接近28mm
顶面深度多帧稳定
桌面平面残差达标
RGB-D重投影误差达标
中心时间标准差达标
方向属于已验证方向集合
```

推荐初始门控：

```text
red_area >= 2000px
top_points >= 30
depth_valid_fraction >= 0.03
top_height误差 <= 6mm
连续5帧中心标准差 <= 3mm
连续5帧方向标准差 <= 3°
```

注意：

```text
3%是当前稀疏深度的临时下限，不是最终质量标准
```

任何门控失败：

```text
停止自动运动
输出诊断报告
不使用旧位置OFFSET补偿
```

---

## 阶段四：相机系到base系

相机固定在机械臂上，采集姿态固定为home。使用：

```text
T_base_camera = T_base_end(home) @ T_end_camera
```

现有代码链使用：

```text
T_base_grasp = endpoint @ hand2cam @ T_cam_grasp
```

接入时必须统一矩阵含义：

```text
hand2cam：camera frame → end frame
```

不要根据TF名字猜方向。

使用：

```text
home FK
精确 hand2cam_tf_matrix
```

输出：

```text
center_base=[x,y,z]
yaw_base
```

质量门控：

```text
center_base是否落在工作区
z是否在桌面上方合理范围
与上一帧移动是否超过物理速度限制
```

不能把固定点网格测量逻辑硬编码进在线模块；网格实验只用于验证base目标精度。

---

## 阶段五：物体方向到ID2

规划器输入：

```text
object_yaw_base
```

规划器输出：

```text
ID2目标pulse
```

立方体方向补充规则：ID2主要改变夹爪滚转，不改变末端整体平面yaw。使用完整FK旋转矩阵，区分夹爪本体方向、指腹平面及开闭轴；现场所说“平行”不自动证明其中某根数学轴的含义。当前R[:,1]的XY投影平行任一组物体边仅为方向候选模型。新增select_cube_edge_min_rotation.py：误差与安全筛选后最小化参考腕位旋转量。默认参考ID2=500，不以偶然停留的880为参考。改变ID2后必须重新计算TCP/IK；若前四轴改变，重新扫描。FK候选永不自动授权执行，仍需高位现场检查，并遵守place -> release -> retreat -> home。

当前经验模型：

```text
yaw≈-12.24° → ID2≈500
yaw≈+22.80° → ID2≈655
yaw≈+32.50° → ID2≈698（外推）
yaw≈-23.03° → ID2≈452（外推）
```

ID2相关TCP偏心用两端成功样本线性近似：

```text
ID2=500修正≈[-1.04,-1.55]mm
ID2=655修正≈[-0.07,-5.84]mm
```

但该模型只适用于：

```text
当前夹爪
当前红木块
当前工作区
当前方向定义
```

超出：

```text
ID2<452
ID2>698
方向偏移未验证
```

自动拒绝。

---

## 阶段六：pitch候选选择

不能固定使用55.2°。候选：

```text
55.2°
50°
45°
40°
35°
```

每个pitch需要计算：

```text
高位IK
接近位IK
抓取位IK
抬升位IK
关节裕量
预计左右指高度差
```

选择规则：

```text
四阶段严格IK全部成功
关节远离极限
预计指尖高度差<=12mm
pitch在45~55.2°标定范围
优先使用已真机成功的pitch
```

当前经验：

```text
C：55.2°成功
E：45°成功
D：55.2°虽能容错成功，但高差约22mm，不应自动放行
```

---

## 阶段七：分阶段执行

在线执行器输入为规划器完整输出，不接受临时pulse手改：

```text
home
→ high
→ 反馈检查
→ near
→ 重新采集RGB/D
→ 自动低位中心检查
→ grasp
→ ID1=550
→ lift20
→ 反馈检查
→ place/release
→ home
```

各阶段门控：

### high

```text
目标在工作区
IK_OK
关节裕量达标
无障碍
```

### near

```text
RGB中心仍稳定
木块轮廓存在
中心预测未跳变
```

### grasp

```text
木块未被推移
中心误差在阈值内
左右高度差门控通过
未碰桌
```

### close

```text
只允许ID1动作
ID1=550需物体专用验证
```

### lift

```text
笛卡尔+20mm
ID1保持550
反馈FK变化
物体是否保持
```

任何阶段失败：

```text
停止
保持/回撤到安全位
不自动补偿
不重复闭合
```

---

## 感知在线化顺序

不要一次把RGB、Depth、GPD、运动全接上。按顺序：

### P0：离线复现

使用已保存：

```text
/ws/docs/真机/tmp/data/aurora930_1791375733_092000000_raw.pcd
/ws/docs/真机/tmp/data/aurora930_1791375733_092000000.png
```

输出：

```text
center_camera
center_base
object_yaw
质量报告
```

与网格实测位置比较。

验收：

```text
base XY误差<=5mm
方向误差<=5°
```

### P1：多位置离线

使用C/D/E对应位置的图像/点云，比较：

```text
感知center_base
网格实测center_base
```

至少5个位置：

```text
原位置、移动位置、C、D、E
```

验收：

```text
中位误差<=5mm
95%误差<=8mm
无固定单方向偏差
```

### P2：在线只读

相机持续运行，机械臂home，连续采集：

```text
RGB
Depth
点云
```

只打印：

```text
center_base
方向
质量
推荐pitch/ID2
```

不发送舵机。

### P3：在线高位

自动：

```text
home→high
```

到高位后重新采集并比较：

```text
预测中心
当前夹爪/TCP投影
```

不下降、不闭合。

### P4：单次自主抓取

只有P0~P3通过，才做：

```text
high→near→grasp→close→lift
```

第一次只允许当前已验证红木块。

---

## GPD的角色

当前规则红木块不让GPD决定位置：

```text
RGB轮廓：水平中心
RGB轮廓/PCA：方向
Depth/桌面：高度
物体实测尺寸：中心深度
统一规划器：ID2/pitch/TCP/IK
GPD：仅作为可选抓取方向候选
```

禁止：

```text
GPD hand原点直接作为真实夹爪中心
稀疏点簇质心作为完整木块中心
负分GPD候选进入真机
```

---

## 当前阻塞

### 阻塞A：RGB-D注册语义

当前已知：

```text
align_mode=true时优先同像素取深度
不要额外应用设备TF
```

但仍需离线/标定目标确认：

```text
registered depth/point cloud到底对应哪个像素坐标系
```

### 阻塞B：感知绝对误差

当前只有：

```text
人工网格中心真值
```

需要用C/D/E图像和点云验证感知输出。

### 阻塞C：ID2/pitch模型样本少

已知：

```text
C：ID2=564成功
D：ID2=698容错成功但标准门控拒绝
E：ID2=452、pitch45成功
```

仍缺：

```text
更多ID2中间值
更多pitch45/50位置
```

### 阻塞D：当前未实现自动执行器

目前已有：

```text
只读统一规划器
严格IK查询
大量分阶段动作脚本
```

还没有一个经过审查的：

```text
感知输入→计划→反馈门控→抓取执行器
```

---

## 开发顺序

```text
1. 改造estimate_red_object_center.py：RGB内参、frame、质量门控
2. 写perception_to_base.py：输出统一ObjectPoseBase JSON
3. 接plan_grid_grasp.py：输入base中心，不再输入人工网格坐标
4. 添加RGB方向估计和已验证方向门控
5. 用C/D/E离线数据回归
6. 写read-only online perception loop
7. 写high-only motion executor
8. 写near/grasp/lift安全执行器
9. 只对红木块做一次自主抓取
10. 多位置重复验收
```

## 最终验收

```text
5个不同位置
每个3次
至少14/15成功
无人工XY修正
无手动ID2修正
无碰桌/推移
抬升20mm不掉落
```

在此之前：

```text
不把规划器接入自动闭合
不让GPD hand直接控制机械臂
不创建通用固定OFFSET
```
