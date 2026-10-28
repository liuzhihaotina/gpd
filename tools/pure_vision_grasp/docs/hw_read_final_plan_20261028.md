# 读通道修复：合并方案（2026-10-28）

输入：另一会话的驱动端建议 + 本会话实测证据。本文是最终方案，取代
`hw_read_fix_plan_20261028.md`（P0 之后的路线）与 `hw_read_rootcause_sdk_20261028.md`（根因）。

## 1. 一处实质分歧

| 议题 | 另一会话 | 本会话实测 | 采信 |
|---|---|---|---|
| 舵机是否应答 | 「`success=True, position=[]` 说明**没有有效硬件回复**，加超时修不好，需再查读通道」 | 停掉节点、用同一份 SDK 直连同一根串口：<br>`0105000101 → (1, 5, 0, 257)`<br>`0305006f00 → (3, 5, 0, 111)`<br>status=0，位置正确 → **舵机一直在应答** | **本会话** |

结论：这不是「舵机不应答」，是「节点进程取不到应答」。两者修法完全不同：
- 舵机不应答 → 查硬件/供电
- 节点取不到 → 修驱动的取包逻辑（本文方案）

## 2. 一致的部分（全部采纳）

1. **必须修驱动端，不能只在客户端加超时。**
   客户端 `servo_delta_move` 已有 `hw_read_timeout_s`，但 SDK 里是
   `bus_servo_queue.get(block=True)` 无期限等待，客户端放弃后服务回调仍可能挂着。
2. **读要有界**：一次查询、有上限等待、校验 CRC + 回复 ID + 命令字；
   超时或空回复返回**明确失败**，不填缓存、不重试。
3. **读写共用总线操作锁**，不能另开一个 `/dev/rrc`。
4. **`servo_delta_move.py --source cache` 不能伪装成相对硬件运动。**
   `servo_states` 是命令目标缓存，用它算 ±10 只是死推算。若启用，必须显式标注
   （状态名改为 `CACHE_DEAD_RECKONING`），且不得用于「到位确认」和 `STALLED` 判据。
5. **顺序**：先在假串口上验证驱动补丁 → 容器内真机读验证 → 才允许发 ID1 动作。

## 3. 最终方案

### 3.1 驱动补丁（容器内 `ros_robot_controller_sdk.py`）

改三处，都在 SDK 内部，不动 ROS 接口签名：

```python
# 216: 单槽队列 → 有界队列
self.bus_servo_queue = queue.Queue(maxsize=64)

# 583: 有界读 + 应答匹配
def bus_servo_read_and_unpack(self, servo_id, cmd, unpack, timeout=0.3):
    with self.servo_read_lock:                      # 与写入共用同一把锁
        while True:                                 # 清陈旧包
            try: self.bus_servo_queue.get_nowait()
            except queue.Empty: break
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo_id])
        deadline = time.time() + timeout
        while time.time() < deadline:
            try: data = self.bus_servo_queue.get(timeout=0.05)
            except queue.Empty: continue
            sid, rcmd, status, *info = struct.unpack(unpack, data)
            if sid != servo_id or rcmd != cmd:      # 不是本次应答 → 丢弃继续等
                continue
            return info if status == 0 else None
        raise TimeoutError(f'bus_servo_read_timeout id={servo_id} cmd=0x{cmd:02X}')
```

CRC 已在 `recv_task` 里校验过（不对的帧不会进队列），因此补丁不重复校验，
但要**保留 `recv_task` 的丢弃计数**，便于观测。

### 3.2 错误语义上浮（节点侧 `ros_robot_controller_node.py`）

现状：`response.success = True` 恒为真，`None` 被静默跳过 → 上层永远看到「成功 + 空」。
改：

```python
try:
    state = self.board.bus_servo_read_position(i.id)
except TimeoutError:
    response.success = False
    response.message = f'no_reply id={i.id}'
    return response
```

这样 `get_state` 能区分：`success=True`（有数据）/ `success=False, message=no_reply`（真没回复）。
上位脚本据此报 `bus_silent_all_axes` 或 `bus_timeout`，不再把两种故障混成一个空数组。

### 3.3 客户端（`servo_delta_move.py`）

- 保持「不重试、不填缓存」。
- `--source cache` 的状态名改为 `CACHE_DEAD_RECKONING`，并在 `state_semantics` 里写明
  「命令目标死推算，不是硬件读数，不能证明到位」。
- 默认仍 `REFUSED` 于硬件读取失败（现状正确，不改）。

## 4. 执行顺序与验收

| 步 | 内容 | 验收 | 授权 |
|---|---|---|---|
| S1 | 假串口单测：喂「错误 id 的回包」「不回包」「CRC 坏帧」 | 三种都返回明确错误，不挂死、不污染队列 | 不需要真机 |
| S2 | 容器内备份原 SDK → 打补丁 → 重启 `ros_robot_controller` | — | 需你同意改容器文件 |
| S3 | 连读 12 次（间隔 8 s） | 12/12 非空；`voltage` 不为 0 | 只读 |
| S4 | ID1 ±10 闭环（读→限幅[222,500]→单次发送→动作后再读） | 到位误差 ≤3 pulse；`STALLED` 在顶到物体时触发 | 需动作授权 |
| S5 | 侧视 IBVS 探针 | ID5 的 dx/p ≥0.5 px/pulse | 需动作授权 |

## 5. 风险与回滚

- 补丁只改读路径与队列长度，写路径零改动。
- 备份：`ros_robot_controller_sdk.py.bak-20261028`，回滚 = 覆盖回来 + 重启节点。
- 最坏情况：读超时 → `success=False, no_reply`，比现在的「成功+空」更诚实，不会更糟。
- 不引入第二个 `/dev/rrc` 持有者。

## 6. 与另一会话结论的差异汇总

| 他的判断 | 最终方案 |
|---|---|
| 舵机不应答，需再查读通道 | 已查清：舵机正常应答，问题在节点取包；补丁修取包 |
| 加超时只能让它明确失败 | 同意「明确失败」这点，但补丁同时修**应答匹配**，能真正读到数据，不只是失败得更清楚 |
| 驱动候选 + 假串口验证先行 | 采纳（S1） |
| servo_delta_move 保持 HOLD | 部分采纳：`--source cache` 降级为死推算并显式标注；`--source hw` 在 S3 通过后恢复使用 |
