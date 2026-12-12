# ArmPi Ultra × Isaac Sim / Isaac Lab 并行仿真训练方案

> 版本：2026-12-12 ｜ 适用机器：Lenovo ThinkStation（`lenovo@192.168.1.230`）
> 主体模型：`/home/dir/sim/src/armpi_ultra_description`（ArmPi Ultra，5 轴 + 两指夹爪）

---

## 0. 结论（先看这段）

1. **主力用 Isaac Lab 3.0，不是 Isaac Sim GUI。** Isaac Sim 只做 USD 资产编辑和相机渲染。
2. **物理后端默认 Newton（MJWarp）**，不需要安装 Isaac Sim 就能训练。
3. **架构终版（2026-12-12 晚冒烟实测后）：仿真全上云**（seetacloud 5090 32GB，kitless Newton + Warp 相机渲染 headless 已验证 EXIT=0）。**本机不装 Isaac Lab**，只留：真机接口、URDF 预处理（ROS xacro）、编排/数据枢纽、代理中继。详见 §15。
4. 本机 Docker 容器方案（§4）**降级为可选Fallback**（云实例停机时的本地备份/HIL 场景），非主路径。
5. **分四阶段推进**：资产转换 → Reach → Lift → Place/视觉蒸馏。不要一上来做视觉抓取。
6. 迁移单元 = **git 仓库 + 云上环境路径/重建脚本 + runs/数据**；云环境在数据盘停实例不丢。
7. 云存储是多会话共享：动云磁盘前必读 `/home/dir/log/cloud-registry.md`（sim 资产见其 §3.3）。

---

## 1. 技术栈与版本（2026-12-12 核实）

| 组件 | 版本 | 角色 | 是否必须 |
|---|---|---|---|
| Isaac Lab | **3.0.0**（2026-10-20 GA） | 并行环境 / MDP / PPO / 域随机化 | **必须** |
| Newton (MJWarp) | Isaac Lab 3.0 默认 | GPU 物理求解器 | **推荐** |
| Isaac Sim | **6.2.0** | USD 编辑、RTX 渲染、GUI | 可选 |
| Python | **3.12** | Isaac Lab 要求 | 必须（独立环境） |
| ROS 2 | Humble | 真机 / MoveIt2 / 部署 | 现有容器已有 |

关键事实：

- Isaac Lab 3.0 **默认安装 Newton，标准安装不依赖 Isaac Sim**。
- Isaac Sim 6.2 要求驱动 **≥ 595.58.03**（Linux）；Isaac Lab 仅要求 ≥ 580.65.06。
- Isaac Sim 6.2 最低 GPU：RTX 4080 / **16GB VRAM**；Ubuntu 22.04 已弃用，推荐 24.04。
- Isaac Lab 需要 **Python 3.12**，ROS Humble 容器是 3.10 → **不要装进现有 ROS 容器**。

官方参考：

- 安装：https://docs.nvidia.com/isaaclab/3.0/isaac-lab/installation
- 快速开始：https://docs.nvidia.com/isaaclab/3.0/isaac-lab/quickstart
- SO-101 五轴臂完整教程（最值得抄）：https://docs.nvidia.com/isaaclab/3.0/isaac-lab/tutorial
- Reach 策略 sim2real：https://docs.nvidia.com/isaaclab/3.0/resources/sim-2-real-deployment-of-policies-trained-in-isaac-lab/training-a-reach-policy-for-real-robot-deployment
- Isaac Sim 要求：https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html
- URDF 导入：https://docs.nvidia.com/isaaclab/3.0/isaac-lab/importing-a-new-asset

---

## 2. 本机现状（实测）

| 项 | 现状 | 判断 |
|---|---|---|
| GPU | RTX 5070 Ti **16GB** | 满足最低要求 |
| 驱动 | **595.112.07** | 满足 Isaac Sim 6.2 |
| 宿主 OS | Ubuntu **24.04** | 满足 |
| RAM | 约 **30GB** | 低于 Isaac Sim 推荐 32GB；Newton-only 够用 |
| 磁盘 | 剩余 **737GB** | 够 |
| 当前显存占用 | `pi05_droid` 推理服务占 **7.4GB** | **训练前必须停掉** |
| 现有容器 | `humble_gpd`，`--network=host` | 保持不变 |
| 挂载 | `/home/lenovo/work` → `/home/dir`（ext4，uid 1000） | 新容器沿用 |
| `/ws` | 软链 → `/home/dir/ws` | 新容器同样建软链 |
| uid 1000 写测试 | 写 `/home/dir/sim` **成功** | kitless 镜像可直接写 |

> ⚠️ 显存不隔离：两个容器都看到整张 16GB 卡。训练前停掉 `pi05_droid`，否则 4096 环境跑不动。

---

## 3. 目录布局

```
宿主 /home/lenovo/work              容器 /home/dir
├── ws/                             GPD / ROS 工作区（现有 humble_gpd 用）
├── sim/                            git 仓库（本方案主目录）
│   ├── docs/                       文档（含本文件）
│   ├── src/                        ROS 2 功能包（description / moveit / gazebo）
│   ├── scripts/                    编号脚本
│   ├── isaac/                      ★ Isaac 资产与任务
│   │   ├── assets/urdf/            清洗后的 URDF
│   │   ├── assets/usd/             转换后的 USD
│   │   └── tasks/                  manager-based 任务配置
│   ├── docker/                     ★ compose.yaml + 启动脚本
│   ├── archive/                    原始压缩包（不进 git）
│   └── log/                        日志（不进 git）
├── isaaclab/                       Isaac Lab 源码（独立 clone，不嵌套进 sim）
├── runs/                           checkpoint / TensorBoard / 导出策略
├── isaac_cache/                    kitless 缓存（UID 1000 可写）
└── isaac_cache_sim/                Isaac Sim 缓存（UID 1234，需 ACL）
```

原则：

- **一个项目根** `/home/lenovo/work`，多个容器各挂各的用途。
- `isaaclab/` 独立 clone，**不嵌套进 sim 仓库**（避免嵌套 git）。
- `runs/`、`cache/` 不进 git；代码和配置进 git。

---

## 4. 容器与挂载方案（可选 Fallback，主路径见 §15 云）

> 2026-12-12 晚更新：冒烟实测证明仿真可全上云，本节本地容器方案不再是主路径，仅云实例停机/硬件在环时启用。挂载规则（宿主 `/home/lenovo/work` → 容器 `/home/dir`）对任何新容器仍适用。

### 4.1 挂载规则（硬边界）

Docker `-v` 源路径是**宿主路径**，不是当前容器内路径：

```bash
# ✅ 正确：和 humble_gpd 同一条规则
-v /home/lenovo/work:/home/dir:rw

# ❌ 错误：/home/dir 是当前容器内的挂载点
-v /home/dir:/home/dir
```

新容器内同样建软链：`ln -sfn /home/dir/ws /ws`（不要再加第二条 bind）。

### 4.2 容器分工

| 容器 | 镜像 | UID | 网络 | 用途 |
|---|---|---|---|---|
| `humble_gpd`（现有） | `humble_ros2_custom:slim` | root | host | ROS 2 / GPD / 真机，**不动** |
| `armpi-isaac-train` | `nvcr.io/nvidia/isaac-lab:3.0.0-kitless` | **1000** | host | **训练**（Newton，无 Isaac Sim） |
| `armpi-isaac-sim`（按需） | `nvcr.io/nvidia/isaac-sim:6.2.0` | **1234** | host | GUI / USD 编辑 |
| `armpi-isaac-ros2`（联调） | Isaac Lab `ros2` profile（本地构建） | 1000 | host | ROS 2 桥接 |

镜像说明：

- `kitless`：Ubuntu 24.04 + Python 3.12 + Newton + OVPhysX + OVRTX + 4 个 RL 库，压缩约 **15.56GB**，**无 Isaac Sim EULA**。
- `base`：含 Isaac Sim 6.2 + Kit + RTX 渲染。
- `ros2`：base + **ROS 2 Humble**（与现有容器同发行版）。
- 纯 `isaac-sim:6.2.0`：UID **1234**，写挂载目录需 ACL。

### 4.3 训练容器启动（宿主机执行）

```bash
docker run -d --name armpi-isaac-train \
  --gpus all --network=host --ipc=host \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e ROS_DOMAIN_ID=42 \
  -v /home/lenovo/work:/home/dir:rw \
  -v /home/lenovo/work/isaac_cache:/home/isaaclab/.cache:rw \
  -w /home/dir/isaaclab \
  nvcr.io/nvidia/isaac-lab:3.0.0-kitless \
  sleep infinity

docker exec -it armpi-isaac-train bash
# 容器内：
ln -sfn /home/dir/ws /ws
cd /home/dir/isaaclab
isaaclab train --rl_library rsl_rl --task Isaac-Cartpole --num_envs 16
```

### 4.4 compose.yaml 骨架（放 `sim/docker/`）

```yaml
name: armpi-sim

x-gpu: &gpu
  deploy:
    resources:
      reservations:
        devices:
          - driver: nvidia
            count: all
            capabilities: [gpu]

services:
  train:
    <<: *gpu
    profiles: [train]
    image: nvcr.io/nvidia/isaac-lab:3.0.0-kitless
    container_name: armpi-isaac-train
    network_mode: host
    ipc: host
    working_dir: /home/dir/isaaclab
    environment:
      - NVIDIA_DRIVER_CAPABILITIES=all
      - ROS_DOMAIN_ID=42
    volumes:
      - /home/lenovo/work:/home/dir:rw
      - /home/lenovo/work/isaac_cache:/home/isaaclab/.cache:rw
    stdin_open: true
    tty: true
    command: sleep infinity

  sim:
    <<: *gpu
    profiles: [gui]
    image: nvcr.io/nvidia/isaac-sim:6.2.0
    container_name: armpi-isaac-sim
    network_mode: host
    user: "1234:1234"
    environment:
      - ACCEPT_EULA=Y
      - PRIVACY_CONSENT=Y
      - DISPLAY=${DISPLAY}
      - NVIDIA_DRIVER_CAPABILITIES=all
    volumes:
      - /tmp/.X11-unix:/tmp/.X11-unix:rw
      - ${HOME}/.Xauthority:/isaac-sim/.Xauthority:ro
      - /home/lenovo/work/sim:/workspace/sim:ro
      - /home/lenovo/work/isaac_cache_sim:/isaac-sim/.cache:rw
    command: bash
```

用法：

```bash
cd /home/lenovo/work/sim/docker
docker compose --profile train up -d
docker compose exec train bash
docker compose --profile gui up -d sim   # 需要本机显示器
```

### 4.5 权限（UID）

- kitless / base / ros2：UID **1000**，与 `/home/dir` 属主一致，**直接可写**。
- 纯 Isaac Sim：UID **1234**，宿主机执行：

```bash
mkdir -p /home/lenovo/work/isaac_cache_sim
sudo setfacl -m u:1234:rwx /home/lenovo/work/isaac_cache_sim
sudo setfacl -d -m u:1234:rwx /home/lenovo/work/isaac_cache_sim
```

> 不要 `chown -R 1234` 整个 work，否则现有容器和你自己都会丢写权限。

---

## 5. 容器间通信

### 5.1 分场景

| 场景 | 通信方式 | 说明 |
|---|---|---|
| **训练** | **不通信**，只共享挂载卷 | checkpoint/日志写 `runs/`，ROS 容器不用起 |
| 在线仿真 / 评估 | host network + ROS 2 DDS | 官方 Isaac Lab compose 全部 `network_mode: host` |
| GUI 远程查看 | Isaac Sim livestream / `--viz viser` | 不要用 X11 转发 / NoMachine |

### 5.2 为什么 host network

- ROS 2 DDS 发现、Isaac Sim WebRTC livestream 都要求真实网络接口。
- 官方明确：**bridge + 端口映射不行**，livestream 信令能连但视频流不通。
- 现有 `humble_gpd` 已是 host network，天然互通。

### 5.3 DDS 域隔离（必须）

现有 ROS 容器没设 `ROS_DOMAIN_ID`（默认 0），真机大概率也是 0。Isaac 仿真若进 0 域，`/joint_states`、`/tf` 会撞车。

```bash
# Isaac 仿真容器
ROS_DOMAIN_ID=42
RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# ROS 容器 / 真机保持 0
# 联调时在 ROS 容器跑 relay 节点：
#   订阅 domain 42 的 /sim/joint_states → 转发到 domain 0 的 /joint_states
```

训练容器若不需要 ROS，**不装 ROS、不开 DDS**，只留共享卷，最稳。

### 5.4 并发写分区

两个容器挂同一目录没问题，但**不要同时写同一文件**：

| 目录 | 写入方 |
|---|---|
| `runs/` | 仅训练容器 |
| `sim/` git 提交 | 仅一个容器 |
| `ws/build`、`ws/install` | 仅 ROS 容器 |
| Isaac Sim GUI 看资产 | `sim:ro` 只读 |

---

## 6. 资产准备（URDF → USD）

### 6.1 展开 xacro（不能直接导入）

```bash
cd /home/dir/sim
source /opt/ros/humble/setup.bash && source install/setup.bash
xacro src/armpi_ultra_description/urdf/armpi_ultra.xacro > isaac/assets/urdf/armpi_ultra.urdf
```

### 6.2 必须清洗的 5 处

| # | 问题 | 处理 |
|---|---|---|
| 1 | 网格路径 `file://...` | 改为 `package://armpi_ultra_description/meshes/...` |
| 2 | `base_link` 碰撞体是 **1.0×1.0×0.025m 大盒子** | 固定底座直接删 collision，或改 `0.29×0.18×0.076` |
| 3 | 碰撞网格约 **68.8 万三角面**（base_link 单个 12.7 万） | 视觉保留，碰撞换简化凸包/长方体/胶囊；夹爪用 `gripper_link_collision.stl` |
| 4 | 关节 effort 全 `1000`、velocity `10`（占位值） | 按舵机改 **1–3 N·m、3–6 rad/s**，否则 RL 学到“瞬移” |
| 5 | 夹爪 6 个 revolute，5 个 mimic 到 `r_joint` | **训练版简化为 1 个 prismatic + 两 finger**，部署再映射回真实开合度 |

其他：去掉 `<gazebo>` / `<transmission>` 标签；保留 `end_effector_link`、`camera_connet_link` 坐标系（观测和挂相机要用），先**不要** `--merge_joints`。

### 6.3 转换命令

```bash
cd /home/dir/isaaclab
uv run --extra importers isaaclab -p scripts/tools/convert_urdf.py \
  /home/dir/sim/isaac/assets/urdf/armpi_ultra.urdf \
  /home/dir/sim/isaac/assets/usd \
  --fix_base \
  --ros_package_path armpi_ultra_description /home/dir/sim/src/armpi_ultra_description \
  --joint_stiffness 0 --joint_damping 0 --joint_target_type none \
  --viz newton_gl
```

转换后必须校验：质量、惯性、关节轴、限位、碰撞、自碰撞。**视觉一致 ≠ 碰撞一致。**

---

## 7. 任务设计（manager-based）

用官方模板生成，不要手写：

```bash
uv run isaaclab --new
# 选 External project、Manager-based、rsl_rl + PPO
```

### 7.1 关键配置（照 SO-101 抄）

```python
scene = SceneCfg(num_envs=4096, env_spacing=0.6, replicate_physics=True)
sim.dt = 1.0 / 120.0
decimation = 4            # 策略 30Hz，与真机控制频率对齐
episode_length_s = 20.0
```

### 7.2 观测 / 动作 / 奖励

- **动作**：5 个臂关节 `RelativeJointPositionActionCfg(scale=0.05)`；夹爪二值开合。
- **观测**（约 33 维）：`joint_pos(5) + joint_vel(5) + prev_action(6) + EE位姿(7) + 物体位姿(7) + 目标(3)`。
- **奖励**：
  - Reach：`exp(-k·距离)`
  - Lift：加“夹爪接触 + 物体离桌高度”
  - 成功给大 bonus；加动作变化率、关节速度惩罚。
- **域随机化**：关节刚度 ±10%、阻尼 75–150%、摩擦 0–0.1 N·m、物体质量/摩擦、初始关节位置 ±7°、执行器延迟 0–20ms。
- **课程**：随机初始位姿 → pre-grasp 位姿 → home 位姿。

### 7.3 ⚠️ 5 自由度限制与舵机 ID 对照

**舵机 ID ↔ URDF 关节编号是反的**（来源：`ws/docs/真机/舵机id对照.png`、`ws/docs/舵机值变化参考.md`、`armpi_droid_mapping.py`）：

| 舵机 ID | 功能 | URDF 关节 | 轴向 |
|---|---|---|---|
| ID6 | 底座转盘 | `joint1` | 偏航 |
| ID5 | 肩 | `joint2` | 俯仰 |
| ID4 | 肘 | `joint3` | 俯仰 |
| ID3 | 腕（相机旁） | `joint4` | 俯仰 |
| ID2 | **夹爪旋转** | `joint5` | **滚转** |
| ID1 | 夹爪开合 | `r_joint` + 5 mimic | 不计入臂 DOF |

口径：**5-DOF 臂（ID6~ID2）+ 1 个夹爪开合执行器（ID1）**，6 个舵机都可动。

腕部只有滚转（ID2）一个自由度，**缺的是腕部侧摆**（与 ID3 俯仰正交的第二个腕关节）。5 关节 < 6 位姿变量，故不能任意 6D 位姿：任意位置可达、滚转可控，但 ID3/4/5 三个俯仰轴平行，**接近方向被锁在底座偏航决定的平面内，不能独立于位置任意指定**。
任务目标应设为“**位置 + 工具朝下 + 可选滚转角**”，不要采 6D 随机姿态。

脉冲↔弧度（部署用，已有标定）：中位 500，D = 0.24°/pulse ≈ 0.004189 rad/pulse；夹爪 pulse 225~631 ↔ 0..1（见 `armpi_droid_mapping.py`）。

---

## 8. 训练与规模

### 8.1 命令流程

```bash
# 1. smoke test
uv run isaaclab zero_agent --task Armpi-Reach-v0 --num_envs 8 --max_steps 100

# 2. 测吞吐/显存，再定 env 数
uv run isaaclab benchmark runtime --task Armpi-Reach-v0 \
  --num_envs 4096 --num_steps 1000 --warmup_steps 50

# 3. 正式训练
uv run isaaclab train --rl_library rsl_rl --task Armpi-Reach-v0 \
  --num_envs 4096 --seed 42 presets=newton_mjwarp

# 4. 回放
uv run isaaclab play --rl_library rsl_rl --task Armpi-Reach-v0 \
  --num_envs 1 --checkpoint latest --viz viser
```

### 8.2 规模建议（16GB）

| 任务类型 | num_envs 起点 | 说明 |
|---|---|---|
| 状态 Reach/Lift | **4096** | SO-101 官方教程同量级；先停 pi05 |
| 显存被占时 | 1024–2048 | pi05 占 7.4GB 时 |
| 视觉 64×48 腕相机 | ~1024 | 先训状态 teacher 再蒸馏 |
| 视觉 128×128 | 256–512 | 不要直接端到端视觉 RL |

Newton 社区基准（Go2）：约 **2× 步进速度、1.64× 端到端吞吐、显存低一个量级**；但 3.0 中 Newton 仍标注 experimental，接触参数需单独校验。

多卡：`train_multigpu` 可用但 experimental；**单卡先跑通再谈**。

---

## 9. Sim2Real 部署

真机链路：ROS 2 Humble + MoveIt2 + `arm_controller` / `gripper_controller`。

1. 策略导出 **ONNX / TorchScript**（Isaac Lab LEAPP / export 流程）。
2. 写 **30Hz ROS 2 节点**：订阅 `/joint_states`，发布 `JointTrajectory` 到 `arm_controller`，夹爪走 `gripper_controller`。
3. **三一致**：
   - 观测一致：关节顺序 / 单位 / 零位
   - 响应一致：PD 增益 / 延迟 / 摩擦
   - 输出一致：action scale / 限幅 / 平滑
4. 先回放固定轨迹核对关节符号和零位，再跑策略。
5. 必须有**看门狗、限位、急停、退出回 home**。

参考：Reach sim2real 教程（观测/动作/域随机化范例）见第 1 节链接。

---

## 10. 分阶段路线图

| 阶段 | 任务 | 目的 | 预估 |
|---|---|---|---|
| **0** | 资产转换 + 空场景站立 | 验证质量/惯性/关节轴/碰撞 | 1–2 天 |
| **1** | **Reach**：末端到随机 3D 点 | 打通训练/部署链路 | 2–4 天 |
| **2** | **Lift**：抓方块抬起 | 接触、夹爪、奖励设计 | 1–2 周 |
| **3** | **Place / 视觉蒸馏** | 长时序、D435i 相机 | 2–4 周 |

> 先做阶段 0 + Reach，不要直接上抓取。

---

## 11. 迁移方案

迁移单元 = 四样，**不是容器本身**：

```
1. docker/compose.yaml 或启动脚本   ← 固定镜像 tag、挂载、网络
2. 镜像 tag（或 docker save tar）   ← isaac-lab:3.0.0-kitless 等
3. git 仓库                         ← sim/、isaaclab/
4. /home/lenovo/work/{runs,cache}   ← checkpoint、缓存（可选）
```

新机器操作：

```bash
# 先验驱动和容器 GPU
nvidia-smi
docker run --rm --gpus all nvcr.io/nvidia/cuda:13.0.0-base-ubuntu24.04 nvidia-smi

# 在线拉取
docker pull nvcr.io/nvidia/isaac-lab:3.0.0-kitless

# 离线搬运（约 15GB+）
docker save nvcr.io/nvidia/isaac-lab:3.0.0-kitless | gzip > isaac-lab-kitless.tar.gz
docker load < isaac-lab-kitless.tar.gz

# 数据
rsync -a /home/lenovo/work/{sim,isaaclab,runs} new:/home/lenovo/work/
```

前提：新机器必须 **x86_64 + RTX GPU + 驱动 ≥595.58（Isaac Sim）或 ≥580.65（Isaac Lab）**。
Docker 解决依赖可复现，**不解决老驱动、无 RT 核心、ARM 差异**。

> 备选：kitless 训练用宿主机 `uv` 环境也很可迁移（`git clone + uv sync`），不一定非要 15GB 镜像。Docker 最大价值是隔离 Isaac Sim/Omniverse 的“脏依赖”。

---

## 12. 风险与坑（汇总）

| # | 坑 | 对策 |
|---|---|---|
| 1 | 5 DOF 不能任意 6D 位姿（腕部有滚转 ID2、缺侧摆；舵机 ID 与 URDF 关节编号相反，见 §7.3） | 目标设“位置 + 工具朝下 + 可选滚转角” |
| 2 | 夹爪 6 revolute + mimic | 训练版简化为 prismatic |
| 3 | base collision 1m 大盒子 | 删掉或改小 |
| 4 | 68 万三角面碰撞 | 碰撞网格简化 |
| 5 | effort/velocity 占位值 | 按真实舵机改 |
| 6 | xacro 不能直接导入 | 先展开 + 路径改写 |
| 7 | Python 3.10 vs 3.12 | 独立环境/容器，不进 ROS 容器 |
| 8 | UID 1000 vs 1234 | Isaac Sim 缓存目录 ACL |
| 9 | 显存不隔离 | 训练前停 pi05 |
| 10 | RAM 30GB | 不同时跑 GUI + 训练 + ROS |
| 11 | DDS 串域 | Isaac 用 domain 42 + relay |
| 12 | host network 无隔离 | 自管端口/域，不改 bridge |
| 13 | 镜像 15GB+ 拉取慢 | 配 docker daemon 代理 / 离线 save |
| 14 | GUI 容器官方不推荐（显示器已接 NVIDIA DP，硬件障碍已除） | 训练 headless + viser；GUI 按需起，先宿主验证 glxinfo renderer=NVIDIA |
| 15 | 并发写同一文件 | 按目录分区写入 |

---

## 13. 待确认事项（2026-12-12 更新：已全部确认）

1. ~~pi05_droid 是否可停~~ → **已停**，显存空闲 15.1GB，4096 环境无障碍。
2. ~~humble_gpd 启动参数~~ → 已拿到 `docs/assets/humble-gpd.sh`（host network + ipc host + privileged + /dev 挂载 + 代理 + SOFTGL=1）。
3. ~~真机 ROS_DOMAIN_ID~~ → **100**（`ws/scripts/real_grasp.zsh:158`、`docs/真机/实际步骤.md`）。Isaac 用 **42**，不冲突。旧 `start_d435i.sh` 里的 0 是历史遗留。
4. ~~是否需要 GUI~~ → **可选，障碍已消除**（2026-12-12 二次修正：显示器已改接 NVIDIA GPU 的 DP 口）。实测 DRM：`card2`（RTX 5070 Ti，0x10de:2c05）`DP-4 connected`，Intel iGPU（card1）所有输出 disconnected。`humble-gpd.sh` 里“X 跑在 Intel iGPU / llvmpipe”注释是换线前的旧信息，`SOFTGL=1` 可关。容器 GUI（X11 + NVIDIA Vulkan）现在可行，但官方仍不推荐容器 GUI；**训练仍全程 headless + `--viz viser`**，GUI 只在阶段 0 调资产/增益时按需起。默认只拉 `isaac-lab:3.0.0-kitless`；需要 GUI 时再加 `isaac-sim:6.2.0`（UID 1234 + ACL）。
   宿主机验证 X 确实跑在 NVIDIA 上（容器内因 X cookie 查不了，需在宿主执行）：
   ```bash
   glxinfo -B | grep -E "OpenGL renderer|OpenGL vendor"   # 应显示 NVIDIA，而非 llvmpipe
   xrandr --listproviders                                  # 应有 NVIDIA provider
   ```

查 DDS 域的方法（备忘）：

```bash
grep -rn "ROS_DOMAIN_ID" ~/ws/scripts ~/ws/docs/真机/          # ① 查脚本
tr '\0' '\n' < /proc/<节点pid>/environ | grep ROS_DOMAIN_ID    # ② 查进程实际环境（最准）
ROS_DOMAIN_ID=100 ros2 topic list                              # ③ 实测对比
```

---

## 14. 下一步（2026-12-12 晚更新）

主路径已切云（§15）。阶段 0 顺序：

1. **本机**（ROS 容器）：`isaac/10_prepare_urdf.py` —— xacro 展开、路径改写、碰撞简化、参数修正 → `isaac/assets/urdf/armpi_ultra_clean.urdf`
2. 传云（scp/rsync，小文件）→ **云**：`isaac/11_convert_usd.sh`（convert_urdf.py，kitless importers）
3. 云上空场景站立验证 + 夹爪 pulse↔开口标定（真机测点在本机）
4. Reach 任务骨架 → 云上训练/评估

本地 docker/compose（§4）暂缓，除非云停机或 HIL 需求。

---

## 15. 云仿真主机（2026-12-12 实测，主路径）

### 15.1 实例与环境

- 实例：`ssh -p 10423 root@connect.bjb2.seetacloud.com`（5090 32GB，驱动 580.105.08）；与 general_vla/SLA 会话**共享**，动磁盘前读 `/home/dir/log/cloud-registry.md`（sim 资产见其 §3.3）。
- 环境：`/root/autodl-tmp/isaac_smoke/IsaacLab`（release/3.0.0 shallow + `uv sync --frozen`，venv 8.1G，Python 3.12）。**已装好保留，勿重复下载**；停实例不丢（数据盘）。
- 复用：`export PATH=/root/autodl-tmp/bin:$PATH; cd /root/autodl-tmp/isaac_smoke/IsaacLab; uv run --frozen isaaclab ...`
- AutoDL 无 docker；无头用 `--viz none`（无 --headless 参数）。

### 15.2 网络（下载必走隧道）

云直连 GitHub 超时、学术加速已停用、pytorch.org 仅 800KB/s。方法：

```bash
# 230 上开隧道（借本机 mihomo）
ssh -p 10423 -R 17890:127.0.0.1:7890 -N root@connect.bjb2.seetacloud.com &
# 云上
export https_proxy=http://127.0.0.1:17890 http_proxy=http://127.0.0.1:17890
```

实测 ~10MB/s。磁盘约定：一切临时/产物在数据盘，系统盘余 ~5G 勿写。

### 15.3 冒烟结论（证据：云上 smoke_state4.log / smoke_camera3.log）

- 状态：`zero_agent --task Isaac-Cartpole --num_envs 16 --max_steps 50 --viz none presets=newton_mjwarp` ✅
- 相机：`zero_agent --task Isaac-Cartpole-Camera --num_envs 4 --max_steps 30 --viz none presets=newton_mjwarp,newton_renderer` ✅ EXIT=0，观测 (4,6,96,96)。
- **驱动 580 不阻碍 Newton Warp 渲染**（走 CUDA，不依赖 Isaac Sim GUI/595）→ 数据工厂/视觉蒸馏/评估均可上云。

### 15.4 分工终版

| 云 5090 | 本机 230 |
|---|---|
| 仿真+训练+渲染的一切（RL/数据工厂/蒸馏/评估场） | 真机接口（USB 设备，不可替代） |
| 环境在数据盘，按需开机（计时成本） | URDF 预处理（xacro 需 ROS，现有容器） |
| | 编排/数据枢纽（git/脚本/to_lerobot/传输） |
| | 代理中继（mihomo 隧道） |

本机**不装 Isaac Lab**；现有容器不动。唯一本机装 Lab 的理由：HIL 实时对照（后期可选）。

---

## 16. 阶段 0 实测记录（2026-12-12，已通过）

**结果：VERIFY_PASS**（200 步零动作，关节漂移 2e-5 rad，底座漂移 0，无 NaN）。证据：云 `isaac_smoke/verify_final.log`。

链路：本机 `10_prepare_urdf.py` → clean URDF → 云 `11b_convert_flat.py`（平铺 USD）→ 云 `12_verify_asset.py`（manager-based 最小环境）。

### 踩坑与定论（重要，后续任务配置必须遵守）

1. **零质量 body 爆炸**：`end_effector_link` 无 inertial → 补小惯量（1e-3 kg / 1e-6）。清洗脚本已自动补。
2. **显式 PD 稳定性（真正主因）**：指节惯量 ~1e-9 kg·m²，k=100 时稳定步长需微秒级；**必须给 actuator 加 armature=0.05**（舵机转子惯量，URDF 未写）。不加则任何增益都爆炸/NaN。此前误归因于 mimic，实为 armature。
3. **驱动类型匹配**：转换用 `target_type=position` + 增益，环境用 `ImplicitActuatorCfg`；`none`（力控）配位置驱动环境会失控。
4. **分层 USD（interface+payloads+variants）在 Isaac Lab 3.0 Newton ArticulationView 下报 no articulations**；用 `run_asset_transformer=False` 平铺输出（`usd_flat/`）。分层版保留作 GUI 编辑。
5. **mimic**：训练版默认 `--strip-mimic` 去掉（独立驱动+同目标软件耦合）；爆炸主因是 armature 而非 mimic，mimic 保留版待后续复测。
6. **无头参数**：`--viz none` / `--visualizer none`（无 --headless）；3.0 启动用 `add_launcher_args + launch_simulation` 上下文（AppLauncher 已废弃）。
7. **观测容器**：observations 必须是“组的容器类”（ObservationsCfg.policy=ObsCfg），不能直接把 group 当 observations；`concatenate_terms` 放 `__post_init__`。
8. 站立验证初始 z=0.05（base 碰撞盒半高 0.04，避免埋地）。

### 产物位置

- 本机：`sim/isaac/assets/urdf/armpi_ultra_clean.urdf`（+report.json）、`isaac/10/11/11b/12` 脚本
- 云：`/root/autodl-tmp/isaac_smoke/assets/usd_flat/armpi_ultra_clean/armpi_ultra_clean.usda`（训练用资产）

---

## 17. 阶段 1 Reach 结果（2026-12-12，已通过）

**评估：success_rate=99.64%（1024 env × 3 集，判据尾段 30 步平均误差 < 2cm），mean_tail_err=0.8mm。**

- 训练：4096 env × 1500 iter，**502s（8.4 分钟）**，显存 1.4GB；最终训练 position_error ~0.005–0.009 m。
- 定版 checkpoint：云 `runs/reach/20261212_182800_n4096_seed42/model_1499.pt`（第三轮，修正观测后）。
- 评估脚本：`isaac/22_eval_reach.py`（单目标/step 前测误差/尾段判据）。

### 本轮修掉的三个测量/坐标坑（重要）

1. **env_origins**：多 env 下 body_pos_w 是世界系，须减 env_origins 才到 env 局部系。
2. **命令在 root 系**：UniformPoseCommand 的位置相对资产 root（base z=0.05），须 `combine_frame_transforms(root_pos_w, root_quat_w, cmd)` 转世界系（与奖励函数同口径）；漏掉则恒偏 5cm。
3. **auto-reset 污染**：终止步 env 自动重置，step 后测到的是重置态；评估须 step 前测误差、尾段缓冲不含重置步。

前两轮 checkpoint 因观测带坐标偏差被弃用（保留在 runs/ 作对照）；第三轮为定版。

### 下一步候选

- 阶段 2 Lift（加物体/接触/夹爪动作）；
- C 评估场扩展：把真机训的 v2/SLA checkpoint 包进同一 eval  harness 做回归；
- 导出 ONNX（runner.export_policy_to_onnx）供部署链路预演。
