# 常驻伺服节点操作脚本

所有脚本的输出会自动追加到 `/ws/tools/arm_visual_servo_external/log/resident_<时间戳>.log`。

## 使用顺序

```bash
cd /ws/tools/arm_visual_servo_external/src/command
chmod +x *.sh

# 1. 查看节点状态（检查 image_age_s 和 hw_service_ready）
bash 01_status.sh

# 2. 停止节点（摆臂前必须执行）
bash 02_quit.sh

# （手动调整夹爪到理想抓取前位置，木块完整在画面中央，不碰边缘）

# 3. 示教目标位姿
bash 03_teach.sh

# （手动挪开木块 1-2cm）

# 4. 干跑测试（不动臂）
bash 04_dry_run.sh

# （把木块放回挪开的位置）

# 5. 真机运动 - 保守参数（步长4、偏移80、低增益，推荐首次使用）
bash 05_execute_conservative.sh

# 或者：真机运动 - 标准参数（步长8、偏移100）
bash 06_execute_normal.sh

# 6. 拉取运行证据
bash 07_pull.sh

# 7. 停止节点（完成后执行）
bash 02_quit.sh
```

## 参数说明

**05_execute_conservative.sh（保守）：**
- `max_step=4`：单步最多 4 脉冲，减少抖动
- `max_excursion=80`：允许偏离起点 ±80 脉冲
- `gain=0.5`：降低增益，更平滑
- `damping=0.15`：增加阻尼，抑制震荡

**06_execute_normal.sh（标准）：**
- `max_step=8`：单步最多 8 脉冲
- `max_excursion=100`：允许偏离起点 ±100 脉冲
- `gain=0.6`：默认增益
- `damping=0.1`：默认阻尼

## 日志位置

所有日志在 `/ws/tools/arm_visual_servo_external/log/resident_<时间戳>.log`

证据在 `/ws/tools/arm_visual_servo_external/data/tmp/resident_servo_<时间戳>/`

## 故障处理

节点卡死时直接杀进程：

```bash
sshpass -e ssh pi@192.168.43.185 \
  "docker exec ArmPiUltra pkill -f resident_servo_node"
```

然后重新执行 `03_teach.sh`。

## SDK IK 可行性探测

只 import 机器人容器现有 `kinematics` 包，调用纯 `get_ik`；不调 ROS service、
不发布 `/servo_controller`、不运动。

```bash
bash 13_ik_check_candidates.sh \
  --input /ws/tools/arm_visual_servo_external/agent_context/data/grasp_candidates_20261027/candidates.json \
  --output /tmp/ik_check.json

# default rejects solutions with any joint within 80 pulses of 0/1000
# override with --min-joint-margin-pulse 0 for diagnostic-only results
```

结果只是几何候选中心直连 IK 的可行性；`T_tool_tcp`/ID2/路径碰撞未接入。
