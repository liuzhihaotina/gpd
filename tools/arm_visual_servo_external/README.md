# arm_visual_servo_external

外接式Aurora视觉伺服与静态Owner研究代码。厂家驱动文件不在此目录，不应由本项目覆盖。

## 当前状态

- 视觉离线基线与动作对审查均HOLD：归档RGB可量化截断夹爪代理；缺同会话真实六轴、独立高位动作记录与动作后新RGB。见`agent_context/data/visual_baseline_archived_v1/result.json`、`agent_context/data/visual_action_pair_archived_v1/result.json`。局部Jacobian最多作未认证数值拟合，不得用于真机运动。
- 静态Owner核心、SDK overlay：归档SDK＋假串口验收。
- 宿主机只读SSH观察：可见1个fd持有者及4级父链；root复扫仍有1处fd消失竞态，父链不能证明respawn控制。生产backend和真实Owner open/read硬拒绝。结论：`agent_context/data/static_read_no_go_v1.json`，NO-GO。
- OpenSSH/RemoteOps：假SSH runner→宿主机控制面helper→Unix socket→假Owner已贯通；真实HostOps及部署缺失。所有生产构造入口硬拒绝，长驻只读监督原型仅接受本地regular-file假总线；**不能执行生产静态读取**。
- 本目录没有授权时自动连接机器人、停止进程或打开`/dev/rrc`的入口。
- “静态只读”仍包含停原Owner、打开真实串口及SDK RTS/DTR副作用；单独授权必要。

## 目录

```text
src/arm_visual_servo_external/ Python package
  protocol/                   bus protocol and Owner read core
  runtime/                    OS identity, ledger, locks, lifecycle
  remote/                     SSH and remote Owner boundary
  vision/                     RGB features and proposal math
  authorization/              static/probe scope validators
  tools/                      replay, simulation, audit, fake integration
tests/                         unittest regression
README.md                     user-facing status and commands
agent_context/                Agent-only docs, status and evidence index
```

源码按职责归类：

- 协议/Owner核心放`protocol/`；公共OS/持久化基础和交接监督放`runtime/`。
- `remote/`仅放SSH和远端Owner，目前仍是未生产验收原型。
- `vision/`放检测特征、reference、局部Jacobian和proposal/readiness gate。
- `authorization/`只定义静态读与高位探测契约。
- `tools/`按`replay/`、`fake/`、`simulation/`、`audit/`分组；这些是CLI/测试工具，不是公共库。

## 回归测试

从仓库根目录执行：

```bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=/ws/tools/arm_visual_servo_external/src \
OPENBLAS_NUM_THREADS=1 \
python3 -W error::ResourceWarning -m unittest discover \
  -s /ws/tools/arm_visual_servo_external/tests -q
```

当前全套 **395 tests passed**；当前fake链路证据：
`agent_context/data/fake_remote_static_chain_v8/result.json`。
离线审查旧tar源哈希已过时，不能当当前源码的部署许可。

## 关键约束

- 真机目标只能由`/ws/docs/真机/tmp/commands/command_config.py`中的`ROBOT_SSH_TARGET`提供；禁止猜IP或打印凭据。
- ROS生产域100；隔离ROS测试域使用localhost-only专用域。
- `/dev/rrc`只能有一个Owner；原驱动和外接Owner禁止并行打开。
- 超时、CRC/ID错、部分写、日志失败、身份/FD不确定：锁存HOLD；不重试、不自动恢复。
- 静态六轴顺序读取不是同步快照；接收时间不证明硬件采样新鲜度。
- 本目录不提供自动下降、闭爪、回home、盲目反向或恢复厂家Owner功能。
