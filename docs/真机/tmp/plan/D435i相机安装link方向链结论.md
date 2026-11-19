# D435i相机安装link与方向链结论

## 证据

1. 用户实物照片：`/ws/docs/真机/tmp/check_imgs/5ec4a77776f8c75e6ce724f94088927a.jpg`。相机为固定于腕部侧支架的D435i，不是夹爪/指尖。
2. 厂家《机械臂基础控制手册》：`/ws/docs/厂家资料/机械臂基础控制手册.pdf`，PDF印刷页33（文档第35页）写明：“2号舵机上方的金属外壳与相机外壳两条直线呈平行状态”；页37–40说明ID2主副舵盘与夹爪组件连接/拆装。
3. 用户实机viewer观察：改变ID2时，相机画面不随ID2转。

## 结论与置信范围

厂家URDF进一步确认：`camera_connet_joint` 是 fixed joint，parent=`link4`；ID2对应的下游旋转关节为`joint5`，连接`link4 -> link5`。因此操作模型为：

```text
D435i固定在link4
ID2/joint5输出端旋转夹爪，不带动D435i
相机姿态由ID6..ID3决定，ID2不进入T_base_camera
```

手册把ID2壳体与相机壳体平行作为中位偏差检查基准；它支持二者固定在同一侧/机架，但单凭这张静态图无法精确分辨支架是装在ID2固定壳体还是紧邻的ID3输出板。动态viewer检查“不随ID2转”是本结论的关键现场证据。因此软件应先以ID2固定测试确认，不依赖猜测URDF link名称。

## 对旧链影响

旧计算：

```text
T_base_target = T_base_end(ID6..ID2) @ T_end_cam @ T_cam_target
```

会把ID2输出转角错误地乘入相机姿态。D435i手眼候选是在ID2=500采集，所以旧链只可在完全相同的参考脉冲`[500,620,785,50,500]`下诊断使用；不能用于ID2=625/880抓取姿态的相机重定位。

厂家URDF链：

```text
joint4 -> link4
camera_connet_joint (fixed) -> camera_connet_link
joint5 -> link5 -> gripper_link
```

推荐计算：

```text
T_base_camera = T_base_link4(ID6..ID3) @ T_link4_camera
T_base_target = T_base_camera @ T_camera_target
```

推荐链：

```text
T_base_target = T_base_camera_mount(ID6..ID3) @ T_mount_camera @ T_camera_target
```

在缺少厂商精确link/T_mount模型时，当前安全替代是固定D435i观察姿态和ID2=500，以历史完整RGB-D估目标；ID2只在相机坐标转换之后独立规划夹爪方向。

## 下一步验证（只读/受控，不下降）

- 在安全观察高位固定ID6..ID3；夹爪张开。
- 用已有ID2小步高位旋转数据/重新采样，分别估同一静止板或桌面特征在camera坐标中的变换。
- 期望ID2改变前后`T_base_camera`保持不变；物体静止，不重摆。
- 重算相机链时必须使用ID6..ID3安装姿态，不把ID2脉冲放入camera FK。
- 用历史P1–P6、P10–P12先做离线回归；P10–P12前向坐标标签已更正，复核不等于新鲜独立验证。
- `hand2cam_tf_matrix`仍为候选，`deployment_allowed=false`；不覆盖Aurora930配置，不据此直接抓取。

## 现场状态

确认该结论时机械臂未动；另有执行记录最终高位ID2=880仅为高位目视测试。任何后续方向试验都必须先核对实时反馈。持物流程仍固定`place -> release -> retreat -> home`。
