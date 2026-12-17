# 经典 GPD 点云抓取（已归档）

本目录保存深度相机 → 点云 → Grasp Pose Detection（GPD）→ 抓取候选的历史实现，供离线复现和查阅。当前工作请看 [工作区首页](../../README.md)。

## 离线复现

依赖 CMake、C++17、PCL、Eigen 和 OpenCV。以下命令从仓库根目录执行，不需要相机、ROS 2 或机械臂。编译不需要模型；运行示例前，先从本地备份恢复 `tools/gpd/models/lenet/15channels/params/` 下的权重。旧根目录 `build/` 缓存含绝对路径，不能搬来复用。

```bash
cd tools/gpd
cmake -S . -B build
cmake --build build --target gpd_detect_grasps -j2
cd build
GPD_GRASP_CSV=grasps.csv ./detect_grasps ../cfg/eigen_params.cfg ../tutorials/krylon.pcd
```

配置中的 `../cfg` 和 `../models` 相对于运行目录解析，因此要从 `build/` 启动。输出 `build/grasps.csv` 为点云坐标系下的候选位姿，不是机械臂控制指令。

## 目录与旧路径

| 相对本目录 | 内容 |
|---|---|
| [src](src/) · [include](include/) · [cfg](cfg/) | 检测器、头文件与配置 |
| [models](models/README.md) · [pytorch](pytorch/README.md) · [tutorials](tutorials/) | 模型说明、训练工具、示例点云 |
| [aurora930_ros2_pcd_bridge](aurora930_ros2_pcd_bridge/README.md) | ROS 2 点云桥接、分割与可视化 |
| [deptrum_ws](deptrum_ws/README.md) · [scripts](scripts/README.md) | ROS 2 Humble 工作区与历史运行入口 |
| [usb_depth_camera_pcd_bridge](usb_depth_camera_pcd_bridge/README.md) | 独立 C++ 示例，默认使用模拟相机 |
| [docs](docs/README.md) | 原理、架构、相机与历史实验 |

历史资料中的 GPD 工程根 `/ws` 现为 `/ws/tools/gpd`，整仓部署到 `/home/ubuntu/gpd` 时对应 `/home/ubuntu/gpd/tools/gpd`。`ROBOT_REPO` 仍表示整仓根。真机旧环境不会随本地迁移自动更新。共享的 [真机资料](../../docs/真机/) 和 [加速板资料](../../docs/加速板/) 不加 `tools/gpd/` 前缀。

`deptrum_ws/src/aurora930_ros2_pcd_bridge` 是到本目录桥接源码的相对软链接。编译桥接可在本目录运行 `bash scripts/setup_ws.sh`。ROS 默认输出到 `/ws/tools/gpd/aurora930_ros2_pcd_bridge/pcd/`，其他挂载位置用 `output_dir:=...` 指定。权重、SDK、采集数据和运行结果不随 Git 分发，见 [备份清单](../../docs/数据备份清单.md)。

[原始论文](https://arxiv.org/abs/1706.09911) · [上游项目](https://github.com/atenpas/gpd) · [许可证](../../LICENSE.md)
