# aurora930_ros2_pcd_bridge

这个包用于订阅 Aurora930 ROS2 驱动发布的点云话题，并把收到的点云保存成 PCD 文件，方便后续送入 GPD。

## 默认话题

根据你提供的 Aurora930 文档，驱动默认会发布：

- `/aurora/points2` : `sensor_msgs/msg/PointCloud2`

本包默认订阅这个话题。

## 构建

请把本包放到 `deptrum_ws/src/` 或其他 ROS2 工作区的 `src/` 下，然后执行：

```bash
cd ~/deptrum_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aurora930_ros2_pcd_bridge
source install/local_setup.bash
```

## 运行

### 方式 1：直接运行节点

```bash
ros2 run aurora930_ros2_pcd_bridge pc2_to_pcd_node
```

### 方式 2：使用 launch

```bash
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py
```

## 常用参数

- `topic_name`：要订阅的点云话题名，默认 `/aurora/points2`
- `output_dir`：输出 PCD 的目录，默认 `/tmp/aurora930_pcd`
- `file_prefix`：文件名前缀，默认 `aurora930`
- `save_every_frame`：是否保存每一帧，默认 `true`
- `queue_size`：订阅队列大小，默认 `10`

### 示例：改成只保存一帧

```bash
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py save_every_frame:=false
```

### 示例：改输出目录

```bash
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py output_dir:=/home/ubuntu/aurora_pcd
```

### 示例：改订阅话题

如果驱动实际发布的话题不是 `/aurora/points2`，可以这样改：

```bash
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py topic_name:=/your/pointcloud/topic
```

## 使用顺序建议

1. 先启动 Aurora930 驱动：
   ```bash
   ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py
   ```
2. 确认 `ros2 topic list` 里能看到点云话题
3. 再启动本桥接节点，把点云保存成 PCD
4. 再把保存的 PCD 喂给 GPD

## 说明

这个桥接节点的目标是：

- 先把 Aurora930 的 ROS2 点云接出来
- 稳定保存为 PCD
- 后续你可以继续扩展成：
  - 直接转给 GPD 的内存点云
  - 只保存特定条件的帧
  - 录制数据集
