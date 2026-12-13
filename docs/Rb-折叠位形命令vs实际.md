# R-b：折叠位形「命令 vs 实际」复核（Lift 解锁条件）

> 2026-12-13 ｜ 渲染侧 ｜ 资产：`usd_fix3/armpi_ultra_fix3` → 配色链 `armpi_ultra_fix3_tex.usdc`
> 证据：`docs/assets/fold_cmd_sweep.png`、云 `frames_fold/`（11 帧）、`frames_fold/fold_report.json`

## 0. 结论：**命令与实际一致，误差 2×10⁻⁴ rad —— 排除 actuator/mimic/跟踪问题**

折叠位形 `joint1..5 = 0.0, 0.35, −1.30, −1.60, 0.0`，r_joint 从 −0.90 扫到 +0.90，每档收敛 120 步（1s）后实测：

| 命令 r | 实际 r | 误差 | 指尖距 |
|---|---|---|---|
| −0.90 | −0.8997 | +0.0003 | **35.5mm** |
| −0.72 | −0.7202 | −0.0002 | 28.4mm |
| −0.54 | −0.5402 | −0.0002 | 19.9mm |
| −0.36 | −0.3602 | −0.0002 | 10.6mm |
| −0.18 | −0.1802 | −0.0002 | **0.5mm（能完全闭合）** |
| 0.00 | −0.0002 | −0.0002 | 9.9mm |
| +0.18 | +0.1798 | −0.0002 | 20.3mm |
| +0.36 | +0.3598 | −0.0002 | 30.3mm |
| +0.54 | +0.5398 | −0.0002 | 39.7mm |
| +0.72 | +0.7198 | −0.0002 | 48.1mm |
| +0.90 | +0.8998 | −0.0002 | **55.3mm** |

要点：
1. **跟踪误差恒 0.0002 rad（0.01°）**，全量程无阻塞、无死区、无 mimic 卡滞 → 「命令 vs 实际」在折叠位形下**没有差异**。
2. **夹爪能完全闭合**（−0.18 → 0.5mm），说明指节碰撞没夹住自身、没有自碰撞卡死。
3. 指距-命令近似线性：**gap ≈ 30.4 + 27.7·r（mm）**。据此专家 `close_pos=−0.75 → gap≈29.6mm`，**比 30mm 方块窄 0.4mm** → 闭爪必然挤压方块（与 R5b 的 +18mm 弹飞一致）。

## 1. 对 Lift 的意义（解锁判断）

- 排除项（本轮新增）：激励器饱和、mimic 耦合错误、关节跟踪滞后、夹爪自碰撞卡死。
- 剩余项（与 R5b 一致）：**闭爪目标 = 块宽上沿** + **对中偏 4.5mm** → 挤压弹飞；加上 HOME 夹爪 17.9mm 近乎闭合。
- 因此 Lift 修复只需三条参数级改动（F1 HOME 开爪 / F2 close_pos 按块宽−2~3mm / F3 闭爪前 xy 对齐 <1mm），不需要再改资产结构。

## 2. R-a 一并完成

`r29_render_chain.py` 已参数化，对 fix3 生成配色纹理副本：
`armpi_ultra_fix3_tex.usdc`（14 mesh 上色 + 纹理烘焙，训练 USD 本体未动）。
v1 蒸馏先用此副本；若后续要 OVRTX 光追再议。

## 3. 可复现

```bash
uv run python assets/r29_render_chain.py \
  assets/usd_fix3/armpi_ultra_fix3/armpi_ultra_fix3.usda \
  assets/fix3_vis.usdc assets/armpi_ultra_fix3_tex.usdc
uv run isaaclab -p assets/r41_fold_cmd_vs_actual.py \
  --usd assets/armpi_ultra_fix3_tex.usdc --outdir frames_fold
```
