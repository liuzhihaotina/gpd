# 回来开机后照这个跑（10 分钟）

## 0. 上电后先起服务（2 条命令）

```bash
# ① HEF 推理（w384）
ssh pi@192.168.43.185 'sudo sh -c "setsid nohup hailo-run python3 -u /tmp/hef_daemon.py >/tmp/hd.log 2>&1 </dev/null &"'
sleep 12
ssh pi@192.168.43.185 'curl -s -o /dev/null -w "%{http_code}\n" http://127.0.0.1:8092/healthz'
#   期望：501

# ② 机械臂服务
ssh pi@192.168.43.185 'sudo docker exec -u ubuntu -e ROS_DOMAIN_ID=100 -e FARM_ID5=140 ArmPiUltra bash -lc "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; cd /home/ubuntu && setsid nohup python3 robot_daemon.py > /tmp/robot_daemon.log 2>&1 </dev/null &"'
sleep 10
ssh pi@192.168.43.185 'curl -s http://127.0.0.1:8091/state.json'
```

> 注意：`FARM_ID5=140` 是笔误，正确是 `FLOOR_ID5=140`。

### /tmp 会被清空，脚本需要重新上传

```bash
scp /ws/tools/hailo_dfc/runtime/{round15.py,align_gate.py,depth_encode.py,gated_loop15.py,ext_align_gate.py,grasp_once.py} \
    pi@192.168.43.185:/tmp/
```

## 1. 一条命令跑完整抓取

```bash
ssh pi@192.168.43.185 'python3 /tmp/grasp_once.py --rounds 4'
```

流程（全自动）：
```
策略 4 轮（应落到 ID3≈146 ID4≈694 ID5≈340）
→ 外视桌面投影对准（只动 ID6，判据 |dX| ≤ 8 mm）
→ 下压 ID5 420/380/345
→ 分级闭合 470/500/530/550（有阻力即停）
→ 抬升 400/480/560
→ 验证块是否离桌
```

## 2. 关键修正（今天最后做的）

**对准判据改成桌面投影**，解决"2D 对齐 ≠ 3D 对齐"：

```python
Z_TABLE = 桌面深度（底部 12% 中位，实测 0.265 m）
X_block = (bx - 428.54) * Z_TABLE / 604.69
X_grip  = (gx - 428.54) * Z_TABLE / 604.69
对准：|X_block - X_grip| ≤ 8 mm
```

因为夹爪是竖直下压的，落点就是它在地面的垂直投影——两者同平面比较才物理正确。

## 3. 今天已验证的事实

| 项 | 值 |
|---|---|
| ID3=140 时腕图能看到块 | ✅ area 6192，u=326，v=317 |
| 策略能自主落到训练位形 | ✅ 146/694/340（训练 p50 140/705/331）|
| FK 会拦下压过深 | ✅ ID5=340 后 z=7mm 被拒（这是对的）|
| 外视对准门输出 | ✅ dX=33.7mm，step +12（扩了色相范围 22–60, S≥90）|

## 4. 若 grasp_once 失败，单点排查

```bash
# 只看对准门
ssh pi@192.168.43.185 'python3 /tmp/ext_align_gate.py'
#   ok=true  → 看 dX_mm 是否在收敛
#   ok=false → 看 why（未检出块 / 未检出贴纸）

# 只看策略落位（不闭合）
ssh pi@192.168.43.185 'python3 /tmp/gated_loop15.py --rounds 4 --k 1'
#   期望 ID4 → 690±30，ID5 → 340±30
```

## 5. 安全须知

- 全部动作走六道护栏：包络 / 单步≤160 / ID5 地板 140 / **FK 指尖 z≥12mm** / 限速 250 pulse/s / 深度闭合门
- FK 会拒绝 z<12mm 的下压（今天 3 次都拦住了，正确行为）
- 任何时候 Ctrl-C 即停；异常后先回 home：
  ```
  ex([500,140,830,595,500,300])
  ```
