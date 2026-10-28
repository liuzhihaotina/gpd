# 读通道失效：根因在 SDK 的应答队列（2026-10-28）

## 结论

**不是硬件。是 `ros_robot_controller_sdk.py` 的读应答队列设计缺陷。**

特征：六个舵机照常执行写指令；`get_state` 返回 `success=True` 但字段全空；
把 ROS 节点停掉、单独用同一份 SDK 读，**立刻读到正确位置**。

## 决定性实验

停掉 `ros_robot_controller`（释放 `/dev/rrc`），用容器内的 SDK 直接发同样的读请求：

```
id=1 raw=0105000101  unpack=(1, 5, 0, 257)
id=3 raw=0305006f00  unpack=(3, 5, 0, 111)
id=6 raw=060500f801  unpack=(6, 5, 0, 504)
```

格式 `<BBbh` = (servo_id, cmd, status, position)，**status=0，位置正确**。
舵机、总线、供电、适配器全部正常。

同一时刻节点日志里是：

```
[ros_robot_controller]: bus_servo_read_position: None
```

即 SDK 返回了 `None`。

## 缺陷在哪

`ros_robot_controller_sdk.py`：

```python
self.bus_servo_queue = queue.Queue(maxsize=1)      # 216 行：所有总线舵机包共用一个 1 槽队列

def packet_report_serial_servo(self, data):        # 231 行：任何总线舵机包都塞进同一个队列
    try: self.bus_servo_queue.put_nowait(data)
    except queue.Full: pass                        # 满了就丢，静默

def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):   # 583 行
    with self.servo_read_lock:
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo_id])
        data = self.bus_servo_queue.get(block=True)   # ← 取"下一个包"，不校验是不是这次的应答
        servo_id, cmd, success, *info = struct.unpack(unpack, data)
        if success == 0:
            return info                                # 不匹配时静默返回 None
```

三个问题：

1. **不校验应答归属**：`get()` 拿到的可能是别的总线舵机包（位置下发、周期上报等），
   按本次请求的格式硬解，`success` 字节就是垃圾 → 返回 `None`。
2. **单槽队列 + `put_nowait` 丢弃**：并发流量一大，真正的应答被丢掉或被顶掉。
3. **失败静默**：`success != 0` 直接 `return None`，上层 `if state is not None` 就跳过，
   最终表现为"服务成功、字段全空"，把硬件问题伪装成空数据。

这解释了全部现象：

| 现象 | 解释 |
|---|---|
| 写能动 | 写走 `buf_write`，不经这个队列 |
| 读返回空 | 队列里取到的是别的包，解出来 `success != 0` |
| 电池正常 | 电池走 `sys_queue`，函数里会校验 `data[0] == 0x04` |
| 停掉节点后单独读正常 | 没有并发总线流量，队列里只有自己的应答 |
| 早上好、后面坏 | `servo_controller` 开始周期性下发后，队列被别人的包占满 |

## 修复方案（推荐 A）

### A. 补丁 SDK 的读函数（改 1 个文件，约 20 行）

```python
def bus_servo_read_and_unpack(self, servo_id, cmd, unpack, timeout=1.0):
    with self.servo_read_lock:
        while True:                       # 先清掉陈旧的包
            try: self.bus_servo_queue.get_nowait()
            except queue.Empty: break
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo_id])
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                data = self.bus_servo_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            sid, rcmd, success, *info = struct.unpack(unpack, data)
            if sid != servo_id or rcmd != cmd:      # 不是这次的应答，丢弃继续等
                continue
            return info if success == 0 else None
        return None
```

同时把 `bus_servo_queue` 的 `maxsize=1` 改为 `maxsize=64`，减少丢弃。

**影响面**：只影响读；写路径不变。
**风险**：低。最坏情况是读超时返回 None（与现在等价）。
**部署**：改 `/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py`
→ 重启 `ros_robot_controller`。**注意这个文件在容器里，不在 /ws 仓库**，改前先备份，并把补丁同步一份到仓库留档。

### B. 绕开（不改厂商代码）

用 `--source cache`（命令目标缓存）继续跑，配视觉闭环当到达判据。
能干活，但读通道一直坏，`STALLED` 接触判据和到位确认永久缺失。

## 建议

先做 A。它把"读通道"修回来，恢复到位确认与 `STALLED` 判据，后面的侧视 IBVS 才有正确的步长反馈。

## 验收

1. 节点重启后，`get_state` 单舵机返回真实 `position`
2. 连续 12 次读（间隔 8 s）全部非空
3. `side_ibvs.py` 的探针能测出非零增益
4. `--source hw` 的 `STALLED` 在夹爪顶到物体时能触发
