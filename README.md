# ArmPi Ultra 机器人学习工作区

当前主线是**通用语言指令动作（VLA）和学习抓取**。从 [通用 VLA 进展](tools/general_vla/docs/progress.md) 看当前实验，从 [多任务采集说明](tools/general_vla/docs/plan/40_多样任务采集/README.md) 查采集流程。

基于深度相机点云的经典 GPD 抓取已停止推进，源码、配置和复现说明保存在 [tools/gpd/](tools/gpd/README.md)。仓库根目录不再是 CMake 项目。其他项目仍可使用深度相机，不依赖 GPD 构建。

## 项目入口

| 目录 | 内容 |
|---|---|
| [tools/general_vla](tools/general_vla/README.md) | π0.5 / openpi、任务采集、后训练与评估 |
| [tools/diffusion_grasp](tools/diffusion_grasp/README.md) | 专家示范、学习抓取、BC / Diffusion Policy |
| [tools/pure_vision_grasp](tools/pure_vision_grasp/README.md) | 纯视觉伺服、离线拟合与回放 |
| [tools/arm_visual_servo_external](tools/arm_visual_servo_external/README.md) | 外接视觉伺服、只读验证与控制边界 |
| [docs/加速板](docs/加速板/README.md) | Hailo 端侧部署与蒸馏记录 |
| [openvla](openvla/) | OpenVLA 上游参考实现 |
| [tools/gpd](tools/gpd/README.md) | 归档：经典点云检测、Aurora930 / USB 桥接、ROS 2 工作区 |

各项目独立管理依赖和启动脚本。先读对应目录的说明；离线评估不需要启动真机。涉及机械臂运动的操作需单独确认。

## 共享路径与迁移

- [docs/真机/](docs/真机/) 保留在原位。采集、视觉伺服仍使用 `docs/真机/tmp/commands/` 下的相机启动脚本和配置；不要把整个目录当临时文件清理。
- [scripts/check_d435i_health.py](scripts/check_d435i_health.py) 是独立的相机健康检查，不属于 GPD 检测流程。
- 旧 GPD 的 `src/`、`include/`、`cfg/`、`models/`、`deptrum_ws/` 和相机桥接等均以 `tools/gpd/` 为新根。旧路径 `aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py` 只保留兼容软链接，供已有伺服测试和分析脚本导入。
- [共享文档索引](docs/README.md) · [GPD 历史文档](tools/gpd/docs/README.md) · [数据备份清单](docs/数据备份清单.md)

## 数据与版本管理

单仓管理各子项目。新增采集原始数据、模型权重、虚拟环境、构建产物和本机凭据不入库。已有采集元数据按各子项目约定管理。克隆仓库不等于恢复本地数据；迁移机器前另行备份。

经典 GPD 许可证见 [LICENSE.md](LICENSE.md)。各上游项目遵循各自的许可证。
