# candidate 0 当前抓取位姿记录

记录用途：机械臂回 home 后，明天继续恢复当前抓取姿态。

## 最后实际状态

最后动作：按物体 `size_z / 2` 下降约 5.50 mm。

```text
时间点：最后半高下降完成后
ID6~ID1 feedback = [546, 359, 881, 479, 534, 500]
```

注意顺序：

```text
ID6~ID2 = [546, 359, 881, 479, 534]
ID1     = 500
```

ID1 未发送闭合命令，当前保持原开口状态。

## 实际 FK

```text
x = 0.262259 m
y = 0.051168 m
z = 0.010306 m
```

最后严格 IK 请求目标：

```text
x = 0.262465 m
y = 0.052350 m
z = 0.011353 m
pitch = 40.0 deg
```

IK 返回姿态：

```text
rpy = [0.5, 40.0, 11.279999332418816] deg
```

实际 FK 与请求目标差异：

```text
Dx = -0.206 mm
Dy = -1.182 mm
Dz = -1.047 mm
```

后续恢复时，以舵机反馈和实际 FK 为准，不直接假设名义目标已准确执行。

## 方向与抓取设置

```text
pitch = 40 deg
ID2 = 534
```

ID2=534 是在此前 ID2=559 基础上逆时针约 6°，用于改善左爪向下抓取方向。

方向调整前人工观察：

```text
木块基本位于两指中间
两指略有高低差，但用户判断不影响抓取
```

## 物体 metadata

```text
size_x = 0.027314702980220318 m
size_y = 0.025033870711922646 m
size_z = 0.010999977588653564 m
```

动态半高下降量：

```text
size_z * 0.5 = 5.499988794326782 mm
```

metadata 文件：

```text
/home/ubuntu/gpd/gpd_screenshots/object.json
```

## 当前抓取阶段

```text
水平位置：此前人工确认基本居中
ID2方向：ID2=534，用户要求的逆时针修正后状态
高度：最后半高下降完成
夹爪：未闭合
ID1：500
```

当前机械臂仍停在抓取位置，尚未回 home。

## 明天恢复原则

1. 先读取 `/controller_manager/servo_states`。
2. 确认当前是否已经回 home。
3. 若从 home 恢复，不能只用最后名义 IK pulse；优先使用本记录的最终实际 pulse：
   ```text
   ID6~2=[546,359,881,479,534]
   ```
4. 恢复后先人工确认两指位置，再单独规划 ID1 闭合。
5. 不自动闭合、不自动抬升、不自动回 home。
6. 若重新计算 IK，保留：
   ```text
   pitch=40 deg
   ID2=534
   ```
   不要让 IK 返回的默认 ID2=502 覆盖方向修正。

## 相关日志

```text
/ws/docs/真机/tmp/commands/move_candidate0_last_half_height.log
/ws/docs/真机/tmp/commands/set_id2_ccw6.log
```
