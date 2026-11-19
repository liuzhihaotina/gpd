# File map

## Source

- `../src/arm_visual_servo_external/protocol/bounded_servo_readonly.py`: shared protocol core.
- `../src/arm_visual_servo_external/protocol/bus_owner.py`: isolated single-owner bus policy.
- `../src/arm_visual_servo_external/protocol/sdk_overlay.py`: SDK receiver overlay.
- `../src/arm_visual_servo_external/protocol/static_read_acceptance.py`: six-record schema audit; does not read the device.
- `../src/arm_visual_servo_external/runtime/`: process identity, fd scan, lock, journal, ledger, handover/watchdog.
- `../src/arm_visual_servo_external/remote/`: fixed host-side SSH helper transport, read-only host observer, fail-closed control-plane model, and disabled real Owner prototype; production HostOps missing.
- `../src/arm_visual_servo_external/vision/`: RGB features, proxy geometry, offline baseline/action-pair auditors, numeric-only Jacobian fitter, object plane/cluster/OBB geometry with image-space target seed/ROI selection, and proposal gates.
- `../src/arm_visual_servo_external/planning/`: base-frame OBB -> analytic top-down candidates; geometry gates only, strict SDK IK not evaluated.
- `../src/arm_visual_servo_external/authorization/`: static/probe contracts.
- `../src/arm_visual_servo_external/tools/replay/`: separate archived-image diagnostics; do not merge semantics.
- `../src/arm_visual_servo_external/tools/fake/`: synthetic lifecycle/ROS/static Owner tests, including fake SSH runner→control-plane→Unix socket.
- `../src/arm_visual_servo_external/tools/simulation/`: synthetic image/bus simulation.
- `../src/arm_visual_servo_external/tools/audit/`: SDK/startup audits, OBB baseline CLI, OBB overlay, geometry-only grasp candidate CLI; archived/local source only.
- `../src/command/13_ik_check_candidates.py` / `.sh`: read-only SDK `get_ik` probe in the robot container; no service, no servo publish, no motion.

## Agent context

- `../agent_context/docs/current_status.md`: finite current status and milestones.
- `../agent_context/docs/precision_grasping_research_20261027.md`: web research on
  arbitrary-object precise grasping; no hardware authority.
- `../agent_context/docs/calibration_validation_plan_20261027.md`: factory
  calibration validation plan; suspended by user after C0a/C1.
- `../agent_context/docs/optimal_arbitrary_grasp_architecture_20261027.md`:
  resource-constrained optimal architecture: OBB + top-down + relative IBVS +
  D435i side check; factory calibration coarse only.
- `../agent_context/docs/mission.md`: visual-servo mission and hard prohibitions.
- `../agent_context/docs/operation_contract.md`: user/agent responsibilities and HOLD rules.
- `../agent_context/docs/remote_protocol.md`: SSH control-plane and Owner-plane boundary.
- `../agent_context/docs/structure.md`: source layout and test entrypoint.
- `../agent_context/data/manifest.json`: machine-readable local status.
- `../agent_context/data/evidence_index.json`: curated evidence and provenance.
- `../agent_context/data/calibration_validation_plan_v1.json`: machine-readable
  no-motion calibration validation phases/gates; C0a/C1 executed, C0b/C2-C5 pending.
- `../agent_context/data/calibration_validation_20261027/`: C0a/C1 results
  (`summary.json`, provenance, solver audit, audit script); no robot contact.
- `../agent_context/data/obb_baseline_20261027/`: OBB offline baseline, quality
  flags and overlays; no robot contact.
- `../agent_context/data/d435i_view_20261027/`: adjusted D435i view, red-block
  OBB, 4-frame repeatability and overlay; camera frame only, no robot contact.
- `../agent_context/data/grasp_candidates_20261027/`: geometry-only top-down
  candidates from a demo base OBB, plus read-only SDK IK probes; no motion and
  only empirical `END_TCP_M`, no generic `T_tool_tcp`.

## Authoritative external documents

- `/ws/docs/真机/tmp/plan/基于图像视觉伺服抓取_RGB主闭环深度辅助_实施规划.md`
- `/ws/docs/真机/tmp/plan/外接Owner真实静态读取_待授权执行提案.md`
- `/ws/docs/真机/tmp/plan/外接Owner启动副作用审计与静态命令边界.md`
- `/ws/docs/真机/跨物体自主抓取完整规划.md`
- `/ws/docs/真机/实际步骤.md`
- `/ws/factory_calibration_comparison.md`
- `/ws/docs/真机/tmp/data/perception_plane_correction_v1.json`
- `/ws/docs/真机/tmp/commands/command_config.py`
