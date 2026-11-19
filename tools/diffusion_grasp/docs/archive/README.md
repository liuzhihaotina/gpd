# Diffusion Policy 遥操作数据采集

## 目标

采集 50–200 条人工示范，训练 Diffusion Policy 实现任意物体抓取。

---

## 快速开始

### 1. 采集一条示范（~1 分钟）

```bash
cd /ws/tools/diffusion_grasp
python3 scripts/teleoperation.py
```

**键盘控制**：
- `W/S`：横向移动（ID6 ±20）
- `Q/E`：高度调整（ID3 ±15）
- `R/F`：深度/进给（ID5 ±25）
- `A/D`：腕部旋转（ID2 ±20）
- `Space`：闭爪（ID1 +50）
- `O`：张开夹爪（ID1 → 300）
- `ESC`：结束并标注成功/失败

**操作流程**：
1. 放置物体到桌面任意位置
2. 启动脚本，腕部相机画面弹出
3. 用键盘控制机械臂靠近 → 对准 → 闭爪
4. 按 `ESC` 结束
5. 输入 `y`（成功）或 `n`（失败）
6. （可选）输入备注

**输出**：
```
data/episodes/ep_20261101_021530/
    meta.json       # 元信息（起始位姿、包络）
    steps.jsonl     # 每步：状态 + 动作 + 图像路径
    frames/         # 图像序列（step_0000.png, ...）
    label.json      # {success: true/false, note: "..."}
```

---

### 2. 采集 50 条示范（预计 1 小时）

**采集计划**：

| 物体类型 | 数量 | 变化维度 |
|---|---|---|
| 红木块 | 5 | 基准（已验证） |
| 不同颜色块 | 10 | 绿/蓝/黄积木 |
| 圆形物体 | 5 | 球、瓶盖 |
| 圆柱 | 5 | 杯子、笔筒 |
| 方盒 | 5 | 白盒、纸盒 |
| 随机物体 | 20 | 任意桌面物体 |
| **总计** | **50** | 光照变化：正常/暗/逆光 |

**采集技巧**：
- 起始位置随机（左/中/右、近/远）
- 朝向随机（不要每次都摆正）
- 失败轨迹也保存（Diffusion Policy 能学）
- 每 10 条休息一下避免疲劳

**批量采集脚本**（可选）：
```bash
cd /ws/tools/diffusion_grasp
for i in {1..10}; do
    echo "=== Episode $i/10 ==="
    python3 scripts/teleoperation.py
    read -p "摆放下一个物体后按回车继续..."
done
```

---

## 数据质量检查

### 查看已采集数据

```bash
cd /ws/tools/diffusion_grasp
python3 -c "
import json
from pathlib import Path

episodes = sorted(Path('data/episodes').glob('ep_*'))
total = len(episodes)
success = sum(1 for ep in episodes if (ep/'label.json').exists() and json.loads((ep/'label.json').read_text())['success'])

print(f'总集数: {total}')
print(f'成功: {success} ({success/total*100:.0f}%)')
print(f'失败: {total-success}')
print(f'未标注: {sum(1 for ep in episodes if not (ep/"label.json").exists())}')
"
```

### 回放示范（未实现）

```bash
python3 scripts/teleoperation.py --replay 5  # 回放第 5 集
```

---

## 数据格式

### `steps.jsonl`（每行一条记录）

```json
{
  "step": 0,
  "tag": "start",
  "timestamp": 0.0,
  "state": {
    "axes": {"1": 300, "2": 500, "3": 113, "4": 830, "5": 595, "6": 500},
    "features": {"u": 288.5, "v": 223.4, "w": 82.1, "s": 78.5, ...}
  },
  "action": null,
  "frame": "step_0000.png"
}
```

### `label.json`

```json
{
  "success": true,
  "note": "红木块，正常光照",
  "labeled_at": "2026-11-01 02:15:45"
}
```

---

## 安全机制

### 1. 包络检查（Envelope）
- 基于标定表的机械极限，向内留 5 pulse
- 超出范围的动作自动拒绝

### 2. 近场保护
- 木块宽度 `w > 170 px` 时进入近场
- ID4（深度轴）单步限制 ≤6 pulse

### 3. 失速检测
- 实际移动 < 请求的 40% → 判定失速
- 自动停止并提示

### 4. 单步限制
- 所有轴单步 ≤30 pulse
- 避免过大冲击

---

## 故障排查

### 问题 1：OpenCV 窗口不显示

**原因**：本机无 X11 显示  
**解决**：
```bash
# SSH 时启用 X11 转发
ssh -X user@host

# 或使用 VNC/远程桌面
```

### 问题 2：`StepChannel` 连接失败

**原因**：容器内常驻服务未启动  
**解决**：
```bash
# 先运行 pure_vision_grasp 的初始化
cd /ws/tools/pure_vision_grasp
python3 scripts/step_client.py  # 测试连接
```

### 问题 3：舵机总线静默

**症状**：动作执行后位置全空或不变  
**解决**：
```bash
bash /ws/tools/arm_visual_servo_external/src/command/12_hw_recover.sh
```

### 问题 4：闭爪后木块掉落

**原因**：ID1 探针未实现，只是固定增量  
**说明**：遥操作阶段这是正常的，训练后策略会学到「何时停止闭爪」

---

## 下一步

### 数据采集完成后（≥50 集）

1. **打包数据**：
   ```bash
   cd /ws/tools/diffusion_grasp
   tar czf episodes_$(date +%Y%m%d).tar.gz data/episodes/
   ```

2. **上传到云端 GPU 服务器**

3. **训练 Diffusion Policy**：
   - 参考 `real-stanford/diffusion_policy` 仓库
   - 适配你的 4 轴动作空间（ID3/ID5/ID6/ID1）
   - 训练配置：batch 256, steps 100k, 2–4 小时

4. **下载权重并部署**：
   ```bash
   # 本机 CPU 推理（~2.2 Hz）
   python3 scripts/deploy_policy.py --model policy.pth
   ```

---

## 参考

- 已验证脚本：`/ws/tools/pure_vision_grasp/data/抓取红木块序列集合/`
- Diffusion Policy 论文：[RSS 2023](https://diffusion-policy.cs.columbia.edu/)
- 当前进度：`/ws/tools/diffusion_grasp/docs/progress.md`
