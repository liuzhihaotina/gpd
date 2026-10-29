# pure_vision_grasp / docs 索引

最后整理：2026-10-28 21:0x

## 当前有效文档

| 文件 | 状态 | 说明 |
|---|---|---|
| `hil_rl_plan_20261028.md` | **CURRENT** | 方向：人工监督采数据 + RL。含 2024–2026 文献、四阶段方案、风险、验收判据 |
| `backlog_20261029.md` | 遗留项：舵机总线间歇静默（先重试绕开） |
| `status_20261028.md` | **CURRENT** | 今天实测到的事实（夹爪宽度标定、指尖中点像素、SSH 瓶颈 3 s、已否决的假设） |
| `hw_read_rootcause_sdk_20261028.md` | RESOLVED | 读通道失效的根因（SDK 应答队列缺陷）与补丁。复发时看这份 |
| `resources_local_and_external_20261027.md` | INVENTORY | 本机与外部资源清单、可选开源实现 |

## archive/（保留备查，不再维护）

| 文件 | 为什么归档 |
|---|---|
| `direction_and_status_20261027.md` | 10-27 的状态快照，已被 `status_20261028.md` 取代 |
| `pure_vision_rl_feasibility_20261027.md` | 当时的结论是「先不训练」，已被 `hil_rl_plan_20261028.md` 推翻。文献调研部分仍有价值 |
| `hw_read_fix_plan_20261028.md` | 修复过程稿，已被最终补丁取代 |
| `hw_read_final_plan_20261028.md` | 合并方案稿，修复已落地并验证 12/12 |
| `hw_read_diagnosis_for_session_01a17f45.md` | 另一会话的诊断转抄，结论已被根因文档覆盖 |
| `a6_servo_full_state_readonly_spec_20261027.md` | 只读全状态的规格书；现已通过 ROS service 读到，规格作废 |

## 相关但不在本目录

- 证据数据：`data/*_2026*/findings.md`
- 机器人侧代码：`/ws/tools/arm_visual_servo_external/src/human_direct/`
- 恢复脚本：`/ws/tools/arm_visual_servo_external/src/command/12_hw_recover.sh`

## 行为克隆

- `bc_v1_result_20261029.md`：v1 指标饱和（单一位置 = 背一条路）
- `bc_v2_20261029.md`：两位置合训，ID6 从 0.00 → 1.00'
- `bc_cross_position_20261029.md`：留一位置验证，ID3/ID5 迁移 0.99，ID6 = 0
- `policy_closed_loop_20261029.md`：策略真机闭环抓到木块
