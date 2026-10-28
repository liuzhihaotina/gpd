# 硬件读取失败诊断与修复规划

日期：2026-10-28  
来源：另一 Pi 会话（01a17f37）诊断结果，转给会话 01a17f45

---

## 问题现象

1. `servo_delta_move.py` / `side_ibvs.py` 报 `hardware_read_failed` / `bus_silent_all_axes`
2. 但 `ros2 topic pub /servo_controller` **能动**，说明舵机总线活的

---

## 根因（已定位）

**脚本订阅 `/controller_manager/servo_states` 时消息类型不匹配 → 订阅失败 → 读不到硬件**。

证据链：

1. 脚本订阅 `servo_controller_msgs/msg/ServoStateList`（见 `servo_delta_move.py:643`）
2. 本机（开发机 `/ws/`）执行 `python3 -c "from servo_controller_msgs.msg import ServoStateList"` → `Unknown package 'servo_controller_msgs'`
3. 但 `ros2 topic info /controller_manager/servo_states` → `Type: servo_controller_msgs/msg/ServoStateList`，且话题存在
4. **`servo_controller_msgs` 只在机械臂容器内，本机没这个包 → 类型解析失败 → 订阅挂 → `all_missing=True` → `hardware_read_failed`**

补充事实：

- 用户能 `ros2 topic pub /servo_controller` 动臂 → 在容器内 / 有 `servo_controller_msgs` 的环境
- 机械臂 IP = 192.168.43.185（手机热点，之前 WiFi 是 192.168.1.119）
- 容器内项目路径 = `/home/ubuntu/gpd`
- 容器内 **没有** `arm_visual_servo_external` / `pure_vision_grasp` 代码

---

## 修复方案（三选一，推荐方案 1）

### 方案 1：代码同步进容器（最快）

把本机 `/ws/tools/{arm_visual_servo_external,pure_vision_grasp}` 同步到容器 `/home/ubuntu/gpd/tools/`，之后在容器内跑脚本。

**优势**：  
- 容器有 ROS2 环境 + `servo_controller_msgs`，脚本立刻能跑  
- 与真机部署一致，不引入新环境差异  

**步骤**：

```bash
# 本机执行
export ROBOT_HOST=192.168.43.185
sshpass -p raspberry ssh pi@$ROBOT_HOST \
  "docker exec -u ubuntu ArmPiUltra mkdir -p /home/ubuntu/gpd/tools"

rsync -avz --delete -e "sshpass -p raspberry ssh" \
  /ws/tools/arm_visual_servo_external/ \
  pi@$ROBOT_HOST:/tmp/sync_arm_visual/ && \
sshpass -p raspberry ssh pi@$ROBOT_HOST \
  "docker cp /tmp/sync_arm_visual/. ArmPiUltra:/home/ubuntu/gpd/tools/arm_visual_servo_external/"

rsync -avz --delete -e "sshpass -p raspberry ssh" \
  /ws/tools/pure_vision_grasp/ \
  pi@$ROBOT_HOST:/tmp/sync_pure_vision/ && \
sshpass -p raspberry ssh pi@$ROBOT_HOST \
  "docker cp /tmp/sync_pure_vision/. ArmPiUltra:/home/ubuntu/gpd/tools/pure_vision_grasp/"
```

然后在容器内验证：

```bash
sshpass -p raspberry ssh pi@192.168.43.185 \
  "docker exec -i -u ubuntu ArmPiUltra zsh -c '
    cd /home/ubuntu/gpd/tools/arm_visual_servo_external &&
    python3 src/human_direct/servo_delta_move.py --deltas=0,0,0,0,0,0 --source hw --tolerance 2 --yes
  '"
```

期望：`status=NO_CHANGE_READ_ONLY`，无 `bus_silent_all_axes`。

---

### 方案 2：本机装 `servo_controller_msgs`

从容器拷消息定义 → 本机 colcon build → source → 再跑脚本。

**劣势**：  
- 需构建 ROS2 工作空间（本机无 colcon / ros2？）  
- 引入新依赖，环境差异风险  

**步骤**（略，需先确认本机 ROS2 环境）

---

### 方案 3：改脚本用标准话题

把 `servo_delta_move.py` 订阅改为 `/controller_manager/joint_states`（标准 `sensor_msgs/msg/JointState`，本机肯定有）。

**风险**：  
- 不确定 `joint_states` 是否实时反映硬件读数（可能是命令目标，非实际位置）  
- 需改代码 + 测试，时间 > 方案 1  

---

## 推荐执行顺序

1. **方案 1**：同步代码进容器，立刻验证硬件读取  
2. 若方案 1 通过 → 在容器内跑 `side_ibvs.py` 测探针  
3. 若仍失败 → 读容器内 `/controller_manager/servo_states` 话题，确认消息格式是否变化  

---

## 附：之前 ID1 堵转问题已无关

00:49 的 `lift_test.py` ID1 堵转进保护 → 04:24 总线掉线，这是**已解决的旧问题**（用户物理复位后总线已活）。

当前 `hardware_read_failed` 与堵转无关，纯属**消息类型不匹配导致订阅失败**。

---

**你决定做哪个方案？** 建议先 **方案 1**（5 分钟能完成），通了再说别的。
