# GPD 配置文件

## 核心配置

### aurora930_params.cfg
**Aurora930相机专用配置** - 实际使用

包含：
- workspace（工作空间范围）
- 相机位置
- 采样参数
- OpenVINO模型路径

### eigen_params.cfg
**默认配置** - 示例和测试

使用LeNet分类器，适用于：
- 快速测试
- 无OpenVINO环境
- 教程示例

### ros_eigen_params.cfg / ros_vino_params.cfg
**已删除** — 上游 GPD 的 ROS1 时代配置，本项目走 ROS2 路线，不使用。
需要时可从上游仓库 [atenpas/gpd](https://github.com/atenpas/gpd) 取回。

## 几何配置

### hand_geometry.cfg
夹爪几何参数（手指长度、宽度、深度等）

### image_geometry*.cfg
图像生成参数（通道数、图像尺寸等）

- `image_geometry.cfg` - 默认
- `image_geometry_15channels.cfg` - 15通道（推荐）

## 数据生成

### generate_data.cfg
训练数据生成配置

参见 [pytorch/README.md](../pytorch/README.md) 了解训练流程。

## 配置要点

1. **workspace**: 必须匹配实际场景，用 `segment_object.py` 自动计算
2. **相机位置**: 影响法线估计方向
3. **模型路径**: 相对于运行目录的路径
