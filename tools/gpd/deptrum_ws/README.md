# ROS2 工作区

本目录是ROS2 Humble工作区，包含Aurora930相机驱动和桥接包。

## 目录结构

```
deptrum_ws/
├── src/
│   ├── aurora930_ros2_pcd_bridge → ../../aurora930_ros2_pcd_bridge (软链接)
│   └── deptrum-ros-driver/        # Aurora930相机ROS2驱动
└── (build/install/log/ 由colcon生成，已加入.gitignore)
```

## 软链接说明

`src/aurora930_ros2_pcd_bridge` 是软链接，指向 `tools/gpd/` 下的 `aurora930_ros2_pcd_bridge/`。
这样做的好处：
- 修改一处，两边自动同步（同一inode）
- 无需手动复制代码
- colcon编译的就是仓库最新代码

## 编译

```bash
cd /ws/tools/gpd/deptrum_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aurora930_ros2_pcd_bridge
source install/local_setup.bash
```

## 相机驱动说明

`deptrum-ros-driver/` 包含光鉴科技的相机驱动代码（~63MB，含SDK依赖）。
这是外部依赖，不属于GPD项目核心代码。

如需更新驱动，从光鉴官方获取新版本替换此目录。
