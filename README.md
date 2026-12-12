# ArmPi Ultra 机械臂仿真

本仓库是 **ArmPi Ultra 机械臂的 ROS 2 仿真专题工作区**，整理自幻尔（Hiwonder）官方教程资料《9. URDF 建模及仿真》，用于在本地做 URDF 建模、MoveIt2 运动规划、Ignition Gazebo 物理仿真。

- 分支：`sim`（独立历史，与远程仓库 `main` 不共享提交，仅存放仿真资料）
  - 注意：这是 orphan 分支，**不要**直接 merge 进 `main`（会把 main 的文件视为删除）；如需并入主仓，按目录拷贝或用 subtree。
- 远程：`git@github.com:liuzhihaotina/gpd.git`
- 运行环境：Ubuntu 22.04 + ROS 2 Humble + Ignition Gazebo 6（Fortress）

## 目录结构

```
sim/
├── README.md
├── docs/                      # 教程 PDF
│   ├── 01_虚拟机安装及配置.pdf
│   ├── 02_URDF模型入门.pdf
│   ├── 03_Moveit2仿真.pdf
│   └── 04_Gazebo仿真.pdf
├── src/                       # ROS 2 功能包（colcon 工作区源码）
│   ├── armpi_ultra_description/     # 模型描述：URDF/xacro + STL + RViz
│   ├── armpi_ultra_moveit_config/   # MoveIt2 配置：SRDF、控制器、demo launch
│   └── robot_gazebo/                # Gazebo/Ignition：world、spawn、桥接
├── scripts/                   # 编号脚本，日志写入 log/
├── archive/                   # 原始 simulations.zip（本地备份，不进 git）
└── log/                       # 运行日志（不进 git）
```

## 功能包说明

### armpi_ultra_description（ament_python）
- `urdf/armpi_ultra.xacro`：机械臂本体，`base_link` + `link1`~`link5`，5 个旋转关节 `joint1`~`joint5`（限位 ±2.09 rad）
- `urdf/gripper.urdf.xacro`：两指夹爪（`gripper_joint`、`l_*`/`r_*` 连杆关节）
- `urdf/armpi_ultra.urdf`：等价的纯 URDF 版本
- `meshes/`：16 个 STL 网格
- `launch/display.launch.py`：`robot_state_publisher` + `joint_state_publisher_gui` + RViz
- `launch/rviz.launch.py`、`robot_description.launch.py`：RViz 与描述发布
- `rviz/view.rviz`：模型查看配置

### armpi_ultra_moveit_config（ament_cmake，MoveIt Setup Assistant 生成）
- `config/armpi_ultra.srdf`：规划组 `arm`（joint1~5）与 `gripper`
- `config/armpi_ultra.urdf.xacro`：描述 + `armpi_ultra.ros2_control.xacro`（mock 硬件）
- `config/ros2_controllers.yaml`：`arm_controller` / `gripper_controller`（JointTrajectoryController）+ `joint_state_broadcaster`
- `launch/demo.launch.py`：MoveIt2 + RViz 演示（默认 `mock_components`，`use_gazebo`/`use_real` 可切换）
- 其余：`move_group`、`rsp`、`spawn_controllers`、`setup_assistant`、`warehouse_db` 等标准 launch

### robot_gazebo（ament_python）
- `worlds/empty.sdf`：Ignition Gazebo 空场景（含 physics / user-commands / scene-broadcaster 插件）
- `urdf/robot.gazebo.xacro`：描述 + `ign_ros2_control` 插件 + 关节状态发布
- `urdf/armpi_ultra.gazebo.xacro`：5 轴位置控制接口定义
- `urdf/camera.gazebo.xacro`、`cp_armpi_ultra.xacro`
- `launch/worlds.launch.py`：启动 Ignition + 桥接 + 生成模型（`world_name:=empty`）
- `launch/spawn_model.launch.py`：生成实体并依次 spawn 控制器
- `launch/ros_ign_bridge.launch.py`：ROS ↔ Ignition 话题桥接
- `config/robot_config.yaml`：Ignition 侧控制器配置

## 快速开始

```bash
cd /home/dir/sim

bash scripts/01_check_env.sh     # 1. 检查依赖
bash scripts/00_install_deps.sh  # 2. 缺依赖时安装（需联网，一次性）
bash scripts/02_build.sh         # 3. colcon build

bash scripts/03_rviz_display.sh  # 4a. RViz 看模型、拖动关节
bash scripts/04_moveit_demo.sh   # 4b. MoveIt2 规划演示
bash scripts/05_gazebo_empty.sh  # 4c. Ignition Gazebo 物理仿真
```

所有脚本都会把输出同时写入 `log/<时间戳>_<脚本名>.log`。

> 注意：`display.launch.py` 读取环境变量 `need_compile` 判断用安装空间还是源码路径，脚本里已 `export need_compile=True`；手动执行 launch 时也要带上。

## 环境依赖现状（2026-12-12 容器内实测）

已具备：ROS 2 Humble、Ignition Gazebo 6.16、`xacro`、`robot_state_publisher`、`rviz2`、`ros_gz_bridge`、`ros_ign_gazebo`、`colcon`。

尚缺：`moveit_*`、`moveit_configs_utils`、`gazebo_ros`、`ign_ros2_control`、`controller_manager`、`joint_state_publisher` / `joint_state_publisher_gui`。补齐后再跑 MoveIt2 与 Gazebo 脚本。

## 已知问题 / 注意事项

1. **启动参数名不一致**：`spawn_model.launch.py` 里声明的是 `world`（默认 `robocup_home`），而 `worlds.launch.py` 传的是 `world_name`。只影响该参数的默认值，不影响实际 world 加载（world 由 `worlds.launch.py` 直接指定）。
2. **控制器配置文件名**：`spawn_model.launch.py` 里有个未使用的 `robot_cofig.yaml` 变量；实际插件读取的是 `config/robot_config.yaml`（拼写正确）。
3. **桥接包名**：`ros_ign_bridge.launch.py` 启动的是 `ros_gz_bridge` 下的节点，`package.xml` 声明的却是 `ros_ign_bridge`。Humble 下以实际安装的 `ros_gz_bridge` 为准。
4. **setup.py 引用了不存在的目录**：`robot_gazebo/setup.py` 里 `meshes/*`、`models/*` 等目录在包内并不存在，glob 为空不影响构建。
5. 模型网格文件名大小写为 `.STL`，在 Linux 下区分大小写，勿改名。
6. **本机构建注意**：容器里 `/usr/local` 下的 setuptools 为 80.x，`colcon build --symlink-install` 会因 `setup.py develop --editable` 不被支持而失败；脚本改用普通构建。若之前用过 `--symlink-install`，需先 `rm -rf build install` 再构建（否则清理阶段会报 `--uninstall not recognized`）。

## 资料出处

幻尔科技 ArmPi Ultra 教程资料《9. URDF 建模及仿真》，原始压缩包保留在 `archive/simulations.zip`。
