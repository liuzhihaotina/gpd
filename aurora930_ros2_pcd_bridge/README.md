# Aurora930 ROS2 点云桥接包

Aurora930相机的ROS2集成包，订阅点云话题并保存为PCD文件。

## 快速使用

### 一键抓取
```bash
# 确保相机驱动已启动
ros2 launch deptrum-ros-driver-aurora930 aurora930_launch.py

# 运行抓取流程（自动采集+分割+检测+可视化）
./run_grasp.sh
```

输出：`../gpd_screenshots/grasps.csv` 和 `grasp_best.png`

## 核心工具

### 数据采集
| 脚本 | 用途 | 场景 |
|------|------|------|
| `interactive_capture.py` | 交互式RGB+深度采集 | GUI环境，标记多目标 |
| `interactive_capture_headless.py` | 无GUI采集 | 远程/Docker环境 |
| `multi_frame_fusion.py` | 多帧融合降噪 | 提升点云质量 |

### 抓取流程
| 脚本 | 用途 |
|------|------|
| `run_grasp.sh` | **一键抓取流程**（采集→分割→检测→可视化）|
| `segment_object.py` | 自动分割物体并计算workspace |
| `visualize_grasps.py` | 抓取结果可视化 |
| `auto_grasp.py` | 全自动抓取（采集到机械臂执行）|

### 手眼标定
| 脚本 | 用途 |
|------|------|
| `hand_eye_calib_collect.py` | 采集标定数据 |
| `hand_eye_calib_solve.py` | 计算标定矩阵 |

### 坐标转换
| 脚本 | 用途 |
|------|------|
| `gpd_pose_to_arm.py` | GPD位姿转机械臂坐标 |
| `diagnose_workspace.py` | 诊断工作空间可达性 |

### 分析工具
| 脚本 | 用途 |
|------|------|
| `compare_pcd_photo.py` | 对比点云与RGB图 |
| `analyze_captures.py` | 批量分析采集数据 |
| `recv_pcd_server.py` | HTTP接收文件服务（远程推送）|

## C++ ROS2节点

位置：`src/pc2_to_pcd_node.cpp`

**功能**: 订阅 `/aurora/points2`，保存PCD和RGB图像

**启动**:
```bash
ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
  output_dir:=/path/to/save
```

## 推荐工作流

### 新场景抓取
1. 启动相机驱动
2. 运行 `./run_grasp.sh`（自动完成所有步骤）
3. 查看 `grasp_best.png` 确认结果

### 真机部署
1. 手眼标定: `hand_eye_calib_collect.py` + `hand_eye_calib_solve.py`
2. 运行 `auto_grasp.py`（自动采集→抓取→控制机械臂）

### 调试点云质量
1. 用 `interactive_capture.py` 查看实时点云
2. 用 `compare_pcd_photo.py` 对比RGB和深度
3. 用 `multi_frame_fusion.py` 多帧融合降噪

## 配置文件

- `../cfg/aurora930_params.cfg` - GPD检测参数
- workspace需与场景匹配，`run_grasp.sh`会自动同步

## 详细文档

- [抓取速通指南](../docs/抓取速通指南.md)
- [单独看点云](../docs/单独看点云.md)
- [真机部署](../docs/真机/)
