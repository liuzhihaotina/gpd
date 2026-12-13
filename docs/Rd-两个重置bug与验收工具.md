# R-d：Lift 验收工具就绪 + 两个重置语义 bug（抓取高度失效的真实来源）

> 2026-12-13 夜 ｜ 渲染侧 ｜ 工具：`isaac/r43_verify_policy_lift.py`
> 样本：run `20261213_135739_n4096_seed42/model_2999.pt`，1 env

## 0. 结论（两个 bug，都会单独导致 success=0）

### BUG-1：`reset_grasp_start` 把 30mm 方块塞进**闭合**夹爪（gap 3.7mm）
- 该事件写 `r_joint = −0.105`（闭）+ 方块中心 = `grasp_pos + (0,0,0.005)`
- 方块宽 30mm > 闭合指尖距 3.7mm ⇒ 严重穿模 ⇒ 首步被弹飞
- 实测（保留 curriculum）：f0 时 `d(cube−tipmid)=20.6mm`，f15 已 **465.7mm**，cube_z 一过性冲到 0.0406 后落回
- 影响：30% 的环境每 episode 从"方块已飞出画面"开始 → 这部分样本纯噪声

### BUG-2：`reset_cube` 随机范围可把方块生成在**底座实体内**
- 范围：x ∈ 0.15±0.05 = **[0.10, 0.20]**，y ∈ **[−0.06, 0.06]** → **约 44.3% 的采样落在底座 footprint 内**（蒙特卡洛 2 万次实测）
- 底座 `base_link` 视觉/碰撞包围盒 **288 × 177 × 76 mm**（半 extent 144 × 88.6mm）→ 上面那整片 xx∈[0.10,0.144] 全在底座 footprint 内
- 实测被采样到 (0.107, −0.055)：方块落 **z=0.0023**（本应 0.015）→ **下陷 12.7mm**，等于抓取高度基准整体错位
- 对照：专家轨迹里方块被钉在 (0.15, 0) 时 z=0.0149（正常）→ 说明该现象与 xy 位置强相关，正是这个范围问题

两个 bug 叠加的解释力：抓取高度/闭爪时机全部建立在「cube_z=0.015、方块在掌心」的前提上，而实际 30% 的 reset 让方块飞出或陷进底座 → 策略学不到稳定抓握，评估也永远 0。

## 1. 修复建议（都只改 events，不动资产）

- **B1**：`reset_grasp_start` 里把夹爪设成**开位**再放块，且放块前校验 `gap > cube_size + 4mm`：
  ```python
  for j, sg in GRIP_SIGNS.items():
      q[:, robot.joint_names.index(j)] = sg * 1.1      # open_pos，不是 -0.105
  ...
  cp = gp + torch.tensor([0.0, 0.0, 0.005])
  ```
  或者把方块放在垫中心上方 +0.02m 让它自由落进两指之间。
- **B2**：把 `reset_cube` 的 x 偏移范围改成 **[0.0, +0.05]**（绝对 x ∈ [0.15,0.20]），y 保持 ±0.06；或加一条硬约束：`sqrt((x)^2+(y)^2) > 0.17` 且 `x > 0.15`。底座 288mm 宽，简单起见 x 下限拉到 0.16 最稳。
- **B3（可选）**：给 reset 加断言——reset 后 3 步内 `cube_z ∈ [0.010, 0.020]` 且 `d(cube,tipmid) > 0.03`，否则重采样。这样任何重置 bug 会立刻暴露而不是静默污染训练。

## 2. 验收工具已就绪（等 Lift11 ckpt）

```bash
uv run isaaclab -p assets/r43_verify_policy_lift.py \
  --ckpt runs/lift/<ts>/model_2999.pt \
  --frames 200 --frame-every 2 --no-curriculum \
  --out /root/autodl-tmp/isaac_smoke/verify_lift
```

输出：
- `trace.json`：每步 cube/tipmid/`d`/gap/r_joint/reward/lift_mm
- 近景帧（848×480）
- 严格判据：**抬升 >20mm 且连续 ≥10 步且期间 d(cube,tipmid) <60mm** 才算 OK；若 `max d >200mm` 额外报 `VERIFY_WARN_CUBE_EJECTED`（防"一过性弹起"误判成抓取）

已用该判据验证过：保留 curriculum → 假阳性（弹飞 465mm）被正确判 FAIL；禁用 curriculum → 正常 FAIL（cube 下陷、d 最小 61.6mm，策略在 canonical 起始下够不到块）。

## 3. 一句话给训练侧

> 你们 Lift10/11 的 success 恒 0，先别调奖励——两个 reset bug 会让 30% 样本的"方块状态"从一开始就不物理：一个把方块塞进闭合夹爪弹飞，一个把方块生成在底座里下陷 12.7mm。改 events 两条即可，我用同一 ckpt 复测。
