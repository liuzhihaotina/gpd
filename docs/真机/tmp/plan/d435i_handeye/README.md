# D435i 手眼标定工作目录

状态：准备采集，尚未生成 D435i hand2cam。

## 输入

- board_spec.yaml：AprilTag 36h11、ID 100、标称边长 24.75 mm。
- D435i RGB：`/camera/camera/color/image_raw`。
- D435i CameraInfo：`/camera/camera/color/camera_info`。
- 机械臂 FK：机器人 `/kinematics/get_current_pose`。

## 关键不确定度

纸张有轻微不平整；两侧和额外物体压边。采集期间板不能移动。标记尺寸只有 1 mm 分辨率尺子，正式求解必须做 24.6/24.75/24.9 mm 敏感性分析。

## 采集门槛

- 先检查四个压物位置：全部在标记检测边界外，不投射遮挡阴影。
- 单帧检测 AprilTag 36h11 ID 100。
- 至少 8 个有效姿态，目标 10~12 个。
- 至少 2 个姿态留作验证。
- 每个姿态连续稳定检测，FK 反馈到位。

## 文件隔离

结果只写入 `/ws/docs/真机/tmp/data/d435i_handeye_<timestamp>/` 和本目录。不得覆盖 Aurora930 的 `camera_info.yaml`。
