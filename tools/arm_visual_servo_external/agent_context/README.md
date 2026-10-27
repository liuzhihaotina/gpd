# Agent context

Agent-facing documentation and evidence index for `arm_visual_servo_external`.

## Rules

- Keep content concise, factual, and provenance-bound.
- Prefer links to authoritative source files over duplicated code.
- Mark synthetic, archived, live, and unverified evidence explicitly.
- Never store SSH passwords, tokens, `.env` contents, private keys, or raw
  credentials here.
- Never treat this directory as an execution authorization store.
- Live hardware actions still require explicit runtime authorization and fresh
  evidence.

## Layout

```text
docs/       mission, current status, operation contract, file map, boundaries
data/       JSON evidence index, manifests, and audit summaries
```

## Source of truth

- Code: `../src/`
- Tests: `../tests/`
- Project overview: `../README.md`
- `docs/remote_protocol.md`: SSH control-plane and Owner-plane boundary.
- `docs/structure.md`: package layout and test entrypoint.
- Real-machine plans: `/ws/docs/真机/tmp/plan/`
- Real-machine command configuration: `/ws/docs/真机/tmp/commands/command_config.py`

Useful entrypoints:

- `../pure_vision_grasp/`（A/B 两轨工作区）: 纯视觉抓取方案、A0 离线雅可比拟合
  代码与报告；结论见 `../pure_vision_grasp/data/a0_jacobian_fit_20261027/findings.md`。
- `docs/current_status.md`: finite milestone status.
- `docs/precision_grasping_research_20261027.md`: web research on arbitrary-object
  precise grasping; no hardware authority.
- `docs/calibration_validation_plan_20261027.md`: factory calibration validation
  plan; C0a/C1 executed, then suspended by user.
- `docs/optimal_arbitrary_grasp_architecture_20261027.md`: optimal route with
  existing resources; relative visual servo + D435i side check.
- `data/calibration_validation_20261027/summary.json`: C0a/C1 evidence; offline
  only, no robot contact, physical accuracy not validated.
- `data/obb_baseline_20261027/README.md`: OBB offline baseline, sparse-depth
  flags and overlays; no robot contact.
- `data/d435i_view_20261027/README.md`: adjusted D435i view, red-block OBB and
  4-frame repeatability; camera frame only, no robot contact.
- `data/grasp_candidates_20261027/README.md`: geometry-only top-down candidates
  plus read-only SDK IK probes; no motion, only empirical `END_TCP_M`, no generic `T_tool_tcp`.
- `docs/operation_contract.md`: user/agent responsibilities and HOLD rules.
- `docs/file_map.md`: source and authoritative-document map.
- `docs/source_catalog.md`: A/B responsibilities, shared layers, temporary tools and intentional non-merges.
- `data/manifest.json`: machine-readable offline status.
- `data/evidence_index.json`: curated evidence links and provenance.

This directory contains navigation and curated agent context, not a replacement
for source code, runtime logs, or hardware evidence.
