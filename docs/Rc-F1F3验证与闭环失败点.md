# R-c：F1–F3 生效验证 + 专家闭环失败点精确定位

> 2026-12-13 晚 ｜ 渲染侧 ｜ 对手：训练侧 v2 专家脚本（12:14 版，stiffness=1000/armature=0.5）
> 资产：`armpi_ultra_fix3_tex.usdc`（fix3 + 配色）｜ 1 env 复现，两次运行 2190/2550 采样

## 0. 结论

1. **F1–F3 生效，推块已完全消除** ✅
   - 全程最大单帧位移 **1.9mm @f3**，且当时最近 body = `link1`（128mm 外）→ 属**落地 settle**，非接触推挤。
   - 全 episode 方块总位移 **9.1mm**（旧版 +18mm 弹飞消失），cube_z 峰值 0.0155（未被压、未被顶）。
   - 说明 close_pos=−0.105（gap 27.5mm）已不再挤压方块。

2. **新的（也是当前的）失败点是「闭爪扑空」，不是碰撞** ❌
   - 闭爪瞬间实测：`tipmid = (0.1844, 0.0043, 0.0351)`，`cube = (0.1596, 0.0004, 0.0149)`
   - `cube − tipmid = (−24.9, −3.8, −20.1) mm` → **指尖中点偏高 20.1mm、偏 +X 24.9mm**，合成 32.2mm
   - 此时 gap 已塌到 **7.0mm**（方块不在两指之间）→ 夹空，cube_z 全程 0.0149 不动
   - 两种 off_z 都失败：默认 0.025 → 32.7mm；`--off_z 0` → 32.2mm（**不是 off_z 的事**）

3. **根因 = 专家伺服不收敛 + 换姿后未重新对准**
   - `phase down` 打印时 tip 距块 10.3mm（看起来还行），但到真正闭爪（f1555）时已漂到 32.2mm
   - 期间执行了 `POSES["down"]` 换姿（go() 直接给关节目标），关节大跳后 IK 小步伺服追不上，误差累积
   - 与你们观测到的「8mm 级振荡不收敛」一致，只是最终误差比 8mm 更大（32mm）

## 1. 数据（off_z=0 那次）

| 项 | 值 |
|---|---|
| cube（闭爪时） | (0.1596, 0.0004, 0.0149) |
| tipmid（闭爪时） | (0.1844, 0.0043, 0.0351) |
| d(cube−tipmid) | (−24.9, −3.8, −20.1) mm，模 32.2mm |
| gap | 7.0mm（已闭合过半） |
| cube_z 峰值 | 0.0164（未抬起） |
| 全程最大接触式跳变 | 1.9mm（settle，非接触） |

## 2. 建议

- **验收改用策略**：专家脚本这条线当前不具验收价值（伺服不收敛），用 `runs/lift/*/model_*.pt` 的 1-env rollout 做「抓起证据」更靠谱。我可以直接对它跑追踪 + 录像。
- 若仍想保留专家做示范：闭爪前需要**闭环重对准**——每次 `POSES` 切换后重新测 tipmid 并迭代到 |cube−tipmid| < 2mm 再闭爪；当前 tol=0.003~0.004 是设在 grasp_pos 上，但换姿后误差已达 30mm，说明 tol 判定发生在换姿之前。
- 另：`grasp_pos` 减 `off_z` 的语义要写明——它是「瞄准点 ≠ 指尖中点」，用错会让闭爪高度差一整个 off_z（25mm）。

## 3. 复现

```bash
# 默认 off_z
uv run isaaclab -p assets/r42_trace_expert_v2.py --usd assets/armpi_ultra_fix3_tex.usdc --no-frames --trace-out tr_f3
# off_z=0
uv run isaaclab -p assets/r42_trace_expert_v2.py --usd assets/armpi_ultra_fix3_tex.usdc --off_z 0.0 --no-frames --trace-out tr_offz0
```
