# 无GUI版本快速参考

## 问题说明

**错误**: `cv2.error: Can't initialize GTK backend`

**原因**: Docker容器或SSH远程环境无法访问X11显示服务器

**解决**: 使用无GUI版本（命令行交互）

---

## 快速使用

### 启动工具

```bash
bash docs/D435i/scripts/capture_headless.sh
```

### 交互命令

| 命令 | 说明 | 示例 |
|------|------|------|
| `add <x> <y>` | 添加目标点 | `add 640 360` |
| `list` | 列出所有目标 | `list` |
| `save` | 保存当前帧 | `save` |
| `info` | 显示图像信息 | `info` |
| `clear` | 清除所有目标 | `clear` |
| `quit` | 退出 | `quit` |

### 使用示例

```bash
$ bash docs/D435i/scripts/capture_headless.sh

等待数据流...
✓ 数据流正常 (图像尺寸: 1280x720)

=== 交互模式 ===
[0 个目标] > add 640 360
✓ 目标 #1 已添加:
  像素: (640, 360)
  深度: 0.387m (std=0.003m, valid=95.2%)
  相机系: x=0.123, y=-0.045, z=0.387

[1 个目标] > add 800 300
✓ 目标 #2 已添加:
  像素: (800, 300)
  深度: 0.420m (std=0.004m, valid=94.8%)

[2 个目标] > list
#1: (640,360) depth=0.387m
#2: (800,300) depth=0.420m

[2 个目标] > save
✓ RGB: captured_data/capture_20260819_112000.png
✓ 深度: captured_data/capture_20260819_112000_depth.png
✓ 点云: captured_data/capture_20260819_112000.pcd
✓ 元数据: captured_data/capture_20260819_112000.json

=== 保存完成: 2 个目标 ===

[2 个目标] > quit
```

---

## 自动批量模式

### 创建坐标文件

```bash
cat > coords.txt << 'EOF'
# 格式: x,y
640,360
800,300
500,400
EOF
```

### 批量处理

```bash
python3 aurora930_ros2_pcd_bridge/interactive_capture_headless.py \
  --auto-coords coords.txt \
  --output ./captures
```

---

## 如何确定坐标

### 方法1：从GUI版本获取

在有显示器的本地机器上：
```bash
bash docs/D435i/scripts/capture_v2.sh
# 用鼠标点击物体，终端会显示像素坐标
```

### 方法2：估算坐标

```
图像尺寸: 1280x720
中心点: (640, 360)
左上角: (0, 0)
右下角: (1280, 720)

常用位置:
- 图像中心: 640,360
- 左上1/4: 320,180
- 右上1/4: 960,180
- 左下1/4: 320,540
- 右下1/4: 960,540
```

### 方法3：保存一张RGB图像

```bash
# 1. 先保存一张图像
[0 个目标] > save

# 2. 下载到本地查看
scp user@host:/ws/captured_data/capture_*.png .

# 3. 用图片查看器找到坐标（显示在状态栏）

# 4. 回到远程，添加坐标
[0 个目标] > add 750 420
```

---

## 进阶用法

### 带手眼标定

```bash
python3 aurora930_ros2_pcd_bridge/interactive_capture_headless.py \
  --camera-info ~/ros2_ws/src/peripherals/config/camera_info.yaml \
  --output ./captures
```

输出会包含基座坐标系的3D坐标。

### 调整ROI大小

```bash
python3 aurora930_ros2_pcd_bridge/interactive_capture_headless.py \
  --roi-size 50 \
  --output ./captures
```

ROI大小影响深度统计质量。

---

## 对比：GUI版本 vs 无GUI版本

| 特性 | GUI版本 (V2) | 无GUI版本 (Headless) |
|------|--------------|---------------------|
| 环境要求 | 需要显示器/X11 | 任何环境 |
| 交互方式 | 鼠标点击 | 命令行输入坐标 |
| 实时预览 | ✅ 显示图像 | ❌ 无预览 |
| 深度可视化 | ✅ 热力图 | ❌ 无 |
| 批量处理 | ❌ | ✅ 支持 |
| 功能完整性 | 100% | 95% (缺可视化) |
| 数据保存 | 完全相同 | 完全相同 |

---

## 故障排查

### 问题：等待数据流超时

**解决**：
```bash
# 检查相机是否运行
ros2 node list | grep camera

# 检查话题
ros2 topic hz /camera/camera/color/image_raw
```

### 问题：深度无效

**症状**：`错误: 深度无效`

**解决**：
- 选择不同的坐标（避开反光表面）
- 确保物体在0.2-0.8m范围内
- 增大ROI：`--roi-size 50`

### 问题：坐标超出范围

**症状**：`错误: 坐标超出范围 (x, y)`

**解决**：
- 图像尺寸通常是1280x720
- x范围: 0-1279
- y范围: 0-719

---

## 输出文件格式

与GUI版本完全相同：

```
captured_data/
├── capture_20260819_112000.png        # RGB图像
├── capture_20260819_112000_depth.png  # 深度图（16位）
├── capture_20260819_112000.pcd        # 点云
└── capture_20260819_112000.json       # 元数据
```

JSON格式也完全相同，可以用 `analyze_captures.py` 分析。

---

## 完整工作流示例

### 场景：无显示器环境标记3个目标

```bash
# 1. 启动工具
bash docs/D435i/scripts/capture_headless.sh

# 2. 添加目标
add 640 360   # 中心
add 700 400   # 右下
add 580 320   # 左上

# 3. 查看列表
list

# 4. 保存
save

# 5. 退出
quit

# 6. 分析数据
python3 aurora930_ros2_pcd_bridge/analyze_captures.py ./captured_data --report
```

---

## 文件位置

- **无GUI主程序**: `aurora930_ros2_pcd_bridge/interactive_capture_headless.py`
- **启动脚本**: `docs/D435i/scripts/capture_headless.sh`
- **完整文档**: `docs/D435i/交互式捕捉V2完整指南.md`

---

**创建日期**: 2026-08-19  
**版本**: V2.1 Headless  
**状态**: ✅ 已测试可用
