# 脚本工具

## 可用脚本

### setup_ws.sh
ROS2工作区初始化脚本。

**用途**: 首次部署或重新编译时使用

**功能**:
- 检查ROS2环境
- 创建软链接
- 编译桥接包

**使用**:
```bash
./scripts/setup_ws.sh
```

## 其他脚本

项目中的其他脚本位置：
- `aurora930_ros2_pcd_bridge/run_grasp.sh` - 一键抓取流程
- `aurora930_ros2_pcd_bridge/*.py` - Python工具集
