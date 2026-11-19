# 外接Owner启动副作用审计与静态命令边界

## 范围

只运行本机归档SDK与假串口，不运行真实ROS节点、不打开设备、不连接机器人。SDK/node hash固定后才允许测试导入；overlay使用真实Python接收线程，原Board测试使用禁执行的后台线程替身。

实现：`/ws/tools/arm_visual_servo_external/startup_side_effect_audit.py`。
结果：`../data/external_owner_startup_side_effects_v1/result.json`。

## 三条启动路径必须区分

| 路径 | 打开串口/线程 | 假串口记录的启动命令字节 | 结论 |
|---|---|---|---|
| 归档厂家 `Board` 构造器 | Serial(None,1000000,timeout=5)，RTS=False、DTR=False，setPort/open，启动recv线程 | 0条 | 无应用命令字节不代表无电气副作用；原recv无限循环，无正常关闭协议 |
| 厂家ROS节点初始化 | 先构造Board、enable_reception，建立订阅/服务 | 2条，见下文 | 不是纯只读启动。即使diagnostic模式也包含非BUS初始化写 |
| 外接overlay，非ROS节点 | 复用Board打开过程，替换可停止接收线程，设置短读/写超时 | 0条 | 不运行厂家ROS节点初始化；后续仍须先证实唯一Owner和授权 |

原厂ROS初始化调用按归档AST提取并在假Board重放，不实例化ROS节点，故不声称完成真实ROS启动测试。

### ROS初始化实际字节

1. `pwm_servo_set_offset(1,0)`：
   ```text
   aa55040307010029
   ```
   function=4，PWM舵机1偏差写0；**不是机械臂BUS舵机ID1偏差，也不是无状态变化的查询**。
2. `set_motor_speed([[1,0],[2,0],[3,0],[4,0]])`：
   ```text
   aa5503160104000000000001000000000200000000030000000007
   ```
   function=3，四个电机速度置零；不是机械臂关节位置命令，也不能在未授权范围内静默发送。

不能从SDK构造无write推断完整ROS节点启动无write。未来静态Owner不得为了复用通讯而启动此厂家ROS节点。

## 静态Owner允许命令

六条只读查询，固定顺序，每条最多一次：

| 轴 | query hex |
|---|---|
| ID6 | `aa5505020506ec` |
| ID5 | `aa55050205050e` |
| ID4 | `aa550502050450` |
| ID3 | `aa5505020503d3` |
| ID2 | `aa55050205028d` |
| ID1 | `aa55050205016f` |

参数：BUS_SERVO function=5、payload长度2、command=0x05、单轴ID。假串口接收器独立检查包长、command和ID，并逐条返回模拟值。查询写串口是请求测量，不等价“没有任何串口发送”。

## 静态Owner禁止路径

- bus_servo_set_position、set_offset、save_offset、set_id、torque、stop及限位配置；
- PWM初始化偏差/位置、motor初始化或速度、stepper/conveyor及其他设备写；
- legacy阻塞读取、offset读取、广播、重试和自动恢复旧launch；
- 以外部ROS服务参数打开运动路径。

本次实际调用并验证阻断8类路径：PWM初始化、motor零速、臂位置、臂偏差、偏差保存、臂扭矩、臂stop、legacy位置读取。阻断期间无新增串口字节。其余分类仍依赖overlay阻断通用buf_write及静态查询白名单；这不是防恶意代码的权限边界，Python对象的raw port仍可被可信进程内代码访问。

## 关闭路径

外接overlay：禁接收、置stop Event、cancel_read（若存在）、join<=0.5s、port.close；重复close不新增发送字节，关闭后write/enable_reception拒绝。测试确认实际Python线程退出，假串口关闭。原SDK末尾port.close在无限循环后不可达，测试清理时直接关闭原假port不代表原SDK拥有正常退出机制。进程Supervisor仍必须独立确认fd释放。

## 尚未验证/未解决

- RTS/DTR记录只是Python属性赋值顺序，不能证明真实USB串口open时无毛刺、无复位或其他板级响应。
- 未连接真实设备，归档hash不代表当前真机安装版本。
- 不运行真实ROS节点；callback inventory只说明可达的直接self.board调用，不是完整动态执行轨迹。
- SDK构造中途失败后的fd/线程清理仍需受监督子进程退出和fd检查兜底，不能自动重开。
- overlay当前CRC错误会丢帧；若之后有合法包，底层读可能仍成功。尚不能声称任一线上CRC错误都已锁存失败，后续静态试验必须审查此处并补错误传播。
- 没有生产live launcher、无全机独占联锁；只有假设备交接流程与静态核心，不能直接进行真实切换。

## 下一步

本轮启动字节审计结论可交付，无需继续重复摆板或量高。先补CRC接收错误传播、构造失败清理路径，再把真实静态Owner入口接到受监督启动握手。最后提交具体真机提案：仅静态六轴读取、限制打开/关闭副作用、唯一串口Owner验证与失败后停止；等待明确确认。视觉动作、下降、闭合不在该提案内。
