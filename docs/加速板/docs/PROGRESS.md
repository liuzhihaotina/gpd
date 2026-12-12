# 端侧抓取项目 · 进展与暂停记录

最后更新：2026-12-11（**项目暂停**）
后续可能转向：局域网大模型 / 端侧 VLM 部署方案

---

## 0. 结论先行

```text
今天解决了两个真 bug（解码刻度、闭合高度），真机行为首次"正确"：
  接近段张开 → 下压到 z≈17–28 mm → 闭合
但仍抓空，且定位到两个待解问题：
  ① 横向/前后仍有 1–3 cm 偏差（这次在块"后方"闭合，需要更往前）
  ② 用户怀疑 ID2 旋转方向反了（应逆时针，实际顺时针）
项目在此暂停，不做更多真机尝试。
```

---

## 1. 今天（12-11）完成并验证的三件事

### 1.1 解码刻度修复（训练侧发现，端侧复算确认）

```text
问题：HEF 输出实际范围 [-1.85, 1.86]，我们按 [-1, 1] 解码 → 动作被压缩 1.85 倍 + 夹爪乱闭
修复：重编 HEF，force_range_out=[-2.5, 2.5] 加在 fc1 层 → 解码固定 y = -2.5 + q/255×5
验证：新 HEF 拟合出的等效范围 [-2.512, 2.494]；用固定 ±2.5 解码 vs ONNX：
      MAE 0.00964，5 轴 pulse 差 mean 1.18 / max 3.4
旧值对照：按 [-1,1] 解码 vs ONNX 的 MAE 0.0813 → 改善 8.4 倍
```

产物：

```
/ws/tools/hailo_dfc/work/hef384e/w384_depthonly_15ch.hef   12,670,216 B（±2.5 版）
Pi 上：/opt/hailo-trixie/tmp/model.hef（当前加载的就是这一版）
```

### 1.2 抓取高度的 9 点横向标定（训练侧建议的"缺的那个毫米量"）

```text
位形：ID4 681 / ID5 427（FK z≈16 mm）
拟合：y_mm = 0.2028·u + 0.7659·v − 280.39        残差 p50 1.32 mm，max 2.12 mm（9 点）
增益：dY/dID6 = 1.154 mm/pulse  →  1 pulse ≈ 3.8 px
产物：/tmp/lat_low_fit.json（Pi）、脚本 calib_lat_low.py
```

**这纠正了一个长期错误判断**：之前以为"低位 ID6 对横向几乎无效（0.06 px/pulse）"，
实测在抓取高度是 3.8 px/pulse，完全可用。那次 0.06 的测量本身有问题。

### 1.3 闭合高度改为确定性下压

```text
旧：靠策略自己降到 z，实际常停在 z=43 mm（块顶上方 13 mm）→ 左指顶在块顶面
新：下压循环直到 FK z ≤ 28 mm（每步 ID5 −10，最多 8 步）
效果：最后一次跑到 z=17 mm（ID5=303），确实到位了
```

---

## 2. 今天暴露的两个未解问题

### 2.1 落点仍偏 1–3 cm

```text
最近一次闭合位形 {2:548, 3:136, 4:657, 5:303, 6:472}，z=17 mm
闭合 ID1 430→421→458→497→525（无阻力）→ 两指之间没有块
用户观察：这次在块"后方"闭合，还需要再往前伸
```

可疑因素（按可能性排序）：

```text
① 关节耦合：下压过程中 ID4 从 634 漂到 658（+24 pulse），前伸量被吃掉
   → 折算约 2–3 cm 的前后位移，正好是这次的偏差量级
② ID2 累积：多轮闭环里 ID2 从 500 涨到 548（+48），会改变两指朝向
③ 策略本身的 ID4 目标在收敛中反复（665→672→664→624），存在震荡
```

### 2.2 用户怀疑 ID2 方向反了

```text
观察：应该逆时针，实际顺时针
推测：ID2 的 delta 符号或 pulse→角度映射方向与我们/D435i 观察相反
待验证（10 分钟，暂停前未做）：
  从 HOME 出发，单独给 ID2 +20 与 −20，
  看外视图中夹爪相对块的横向位移方向，与"逆时针"是否一致
```

### 2.3 验证环节这次失效（不是抓取失效）

```text
抬升前后块面积都是 0 → 外视图里当时没有红块（被夹爪遮挡或不在视野）
→ 所以这次的"✗ 未抓住"判定不可靠，真实情况以用户目视"块仍在桌上"为准
改进：验证时应先移开夹爪再拍，或用腕图 + 外视双通道确认
```

---

## 3. 暂停时的系统状态

```text
机械臂       已回/停在 548/135/670/510/472/525（夹爪闭合、抬升后）
robot_daemon :8091  运行中
hef_daemon   :8092  运行中（新 HEF ±2.5）
cam_bridge   :8100  运行中（D435i → HTTP）
Pi 脚本      /tmp 下 8–9 个（重启会清空，源头在 /ws/tools/hailo_dfc/runtime/）
```

## 4. 下次恢复的完整步骤

```bash
# ① 机械臂容器内：停自启 ROS + 两个 launch（必须 source third_party_ros2）
E="export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None;
   source /opt/ros/humble/setup.bash;
   source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash;
   source /home/ubuntu/ros2_ws/install/setup.bash;"
sudo docker exec -u ubuntu ArmPiUltra bash -lc "~/.stop_ros.sh"
sudo docker exec -d -u ubuntu ArmPiUltra bash -lc "$E ros2 launch peripherals depth_camera.launch.py > /tmp/depthcam.log 2>&1"
sudo docker exec -d -u ubuntu ArmPiUltra bash -lc "$E ros2 launch sdk armpi_ultra.launch.py > /tmp/sdk.log 2>&1"

# ② robot_daemon（容器内）
sudo docker exec -d -u ubuntu -e ROS_DOMAIN_ID=100 -e FLOOR_ID5=140 ArmPiUltra bash -lc \
 "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; \
  cd /home/ubuntu && python3 robot_daemon.py > /tmp/robot_daemon.log 2>&1"

# ③ hef_daemon（Pi host，chroot）——注意别用 pkill -f（会杀掉自己）
sudo pkill -TERM -x -f "python3 -u /tmp/hef_daemon.py"
sudo bash -c "nohup hailo-run python3 -u /tmp/hef_daemon.py >/tmp/hd.log 2>&1 </dev/null & disown; sleep 2"

# ④ 本机 D435i + 桥接
bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh
python3 /ws/tools/hailo_dfc/runtime/cam_bridge.py

# ⑤ 脚本同步（/tmp 会清空）
scp /ws/tools/hailo_dfc/runtime/{round15.py,align_gate.py,depth_encode.py,arm_kinematics.py,fk_tip.py,gated_loop15.py,run_grasp_e2e.py,align_low.py,calib_lat_low.py} pi@192.168.1.119:/tmp/

# ⑥ 一条命令跑一次
sshpass -p raspberrypi ssh pi@192.168.1.119 'python3 -u /tmp/run_grasp_e2e.py'
```

注意：本机 IP 变了要同步改 `round15.py` 的 `EXT` 与 `run_grasp_e2e.py` 的 `EXT_CAM`（当前 192.168.1.230）。

---

## 5. 已证伪的路线（不要重复）

```text
· 腕图 v / 面积做闭合判据（块在接触前离开视野）
· 外视白盒/贴纸中点做低位横向判据（贴纸在低位退化、配对跳变）
· 手眼 Kabsch（贴纸中点 ≠ 指尖，残差 37–52 mm）
· 平放 ArUco（掠射投影退化：49.8 px、方正度 10.8%）
· 靠移动块来迁就管线（用户否决）
· 禁用 ID2（方向错，ID2 是两指朝向轴）
```

## 6. 已验证可用的资产

```text
· FK（arm_kinematics.py）+ 六道安全护栏（包络/delta/地板/FK z/限速/闭合门）
· 新 HEF ±2.5 + 固定解码 y=-2.5+q/255×5（可自验）
· 抓取高度横向映射 y_mm(u,v)（残差 1.3 mm）+ dY/dID6 = 1.154 mm/pulse
· 对拍包三份：pkg_20261210 / pkg2_20261211 / pkg3_20261211
```

---

## 7. 若转向"局域网模型 / 端侧 VLM"

需要先确认的四件事（供下一阶段规划）：

```text
① 算力口径：Hailo-10H 只能跑 CNN；VLM（Transformer/注意力）不能上 HEF
   → 端侧 VLM 只能走 CPU（Pi5）或局域网 GPU（开发机/服务器）
② 时延预算：VLM 单次 1–3 s（CPU）或 0.2–0.5 s（局域网 GPU），
   与现有 70 ms 闭环差 1–2 个数量级 → 只能做"低频决策 + 高频执行"
③ 分工建议：VLM 负责"看场景决定抓哪个/往哪走"，几何层（FK+深度）负责毫米级落点
④ 复用：现有的六道护栏、robot_daemon、深度编码、对拍工具链全部可复用
```

---

## 8. 变更日志（只追加）

```text
2026-12-11  解码刻度修复（±2.5 重编+验证）、抓取高度 9 点横向标定、
            确定性下压到 z≤28mm；端到端仍抓空；项目暂停
```
