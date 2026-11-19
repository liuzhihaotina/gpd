# Analytic grasp candidates demo 2026-10-27

Status: `GEOMETRY_ONLY + SDK_IK_PROBE`  
Robot contacted: yes (SSH/docker, pure `get_ik` only). Motion sent: no. Servo publish: no.  
Strict SDK IK: probed, but `T_tool_tcp` not applied.

## Input

`input_base_obb.json` is a **demo OBB**, built from archived
`online_red_object_base_v1.json` plus the known 28 mm red-block dimensions:

- `center_base_m` treated as top center;
- `table_z = top_z - 28 mm = 38.568 mm`;
- no new base transform; no new measurement.

This is not a fresh perception result and not a base-frame accuracy claim.

## Run

```bash
cd /ws/tools/arm_visual_servo_external
PYTHONPATH=src python3 -m arm_visual_servo_external.tools.audit.grasp_candidates \
  --obb-json agent_context/data/grasp_candidates_20261027/input_base_obb.json \
  --table-z-m 0.038568 \
  --workspace 0.05 0.30 0.048 0.25 \
  --output agent_context/data/grasp_candidates_20261027/candidates.json
```

## Result

```text
accepted candidates: 4
rejected:            0
yaw:                 160.54 deg (square-symmetric)
pitches:             55, 50, 45, 40 deg
width:               28 mm
opening required:    32 mm (4 mm margin)
opening clearance:   30 mm
grasp center:        [0.2586, -0.0978, 0.0536] m
pregrasp center:     [0.2586, -0.0978, 0.1286] m
IK status:           NOT_EVALUATED
```

## Exact SDK IK found

Robot container path:

```text
/home/ubuntu/ros2_ws/install/kinematics/lib/python3.10/site-packages/kinematics/
  inverse_kinematics.so
  forward_kinematics.so
  transform.py
```

`kinematics.get_ik` is callable in the container without ROS service or servo
publish. `src/command/13_ik_check_candidates.py` uses it read-only.

Known-pose validation:

```text
home target [0.131123,0,0.101641] / 57.55 deg
computed pulse [500,600.36,825.41,110.26,500]
historical     [500,600,825,110,500]

x+69 target [0.199783,0,0.101343] / 50 deg
computed pulse [500,506.14,791.89,202.42,500]
historical     [500,505,790,201,502]
```

Probe result:

| target used for IK | pregrasp clearance | candidates | strict IK accepted |
|---|---:|---:|---:|
| far center, no tool offset | 60 mm | 4 | 0 |
| far center, no tool offset | 30 mm | 4 | 2 (pitch 45/40) |
| far target, tool-offset endpoint | 30 mm | 4 | **0** |
| near target, tool-offset endpoint | 30 mm | 4 | **3 (pitch 55/50/45)** |
| near target, tool-offset + 80-pulse joint margin | 30 mm | 4 | **1 (pitch 55)** |
| near target, multi-clearance 30/45/60 mm, 80-pulse margin | 3×4 | 12 | **3 (all pitch 55)** |

Far target `r≈0.276 m`: 60 mm pregrasp has no IK for pitches 40–55; 30 mm
center-only pregrasp passes at 45/40. But applying the empirical
`END_TCP_M` tool vector moves the endpoint to `r≈0.326 m`, and **all four
far tool-offset candidates fail strict IK**.

Near demo target from archived `trial13_approx_base`, with the same tool vector
and 30 mm pregrasp, accepts 3/4: pitch 55/50/45; 40 rejected. With a conservative
80-pulse joint margin only pitch 55 remains (grasp margin 102 pulses; pregrasp
margin 188). This confirms the candidate → tool endpoint → SDK strict IK path
works, but `END_TCP_M` is still an empirical vector, not a generic validated
`T_tool_tcp`.

Multi-clearance near demo: 30/45/60 mm pregrasp, pitch 40/45/50/55, tool offset,
80-pulse margin → 12 geometry candidates, **3 strict IK accepted**, all pitch 55
(clearance 30/45/60). Pitch 50/45/40 fail the grip joint margin.

Files: `input_base_obb_near.json`, `candidates_near_tool.json`, `ik_near_tool.json`,
`ik_near_tool_margin80.json`, `candidates_near_multi.json`, `ik_near_multi.json`.

Tool vector used for the probe:

```text
[-0.0407363218, 0.00908331415, -0.03106667297]  # plan_grid END_TCP_M
```

It is an empirical endpoint-to-gripper vector, not a generic validated
`T_tool_tcp`.

Files: `ik_check_pregrasp60.json`, `ik_check_pregrasp30.json`,
`candidates_pregrasp30.json`, `candidates_tool30.json`, `ik_check_tool30.json`.

## X reachability scan

Synthetic base OBB scan at fixed `y=-0.01887 m`, top `z=0.04376 m`, empirical
`END_TCP_M`, pitches 40/45/50/55, pregrasp 30/45/60 mm, 80-pulse margin:

| object x | strict IK accepted |
|---:|---:|
| 0.14 | 0/12 |
| 0.16 | 0/12 |
| 0.18 | 6/12 (pitch 50/55) |
| 0.20 | 11/12 (all pitches) |
| 0.22 | 8/12 (pitch 40/45/50) |
| 0.24 | 4/12 (pitch 40/45) |
| 0.26 | 0/12 |

For this fixed y/z, practical band is roughly **x=0.18–0.24 m**, best at
**x=0.20 m**. This is a synthetic scan, not a full workspace map or fresh
perception. Files: `ik_x_scan_input.json`, `ik_x_scan_result.json`.

## Boundary## Boundary

Input must be a **base-frame** OBB. The CLI rejects non-base/unspecified frames
because it performs no transform. `grasp_candidates.py` does geometry generation
and these gates only:

- opening + margin <= 62 mm;
- table clearance;
- optional radial/z workspace envelope;
- clean OBB quality flags;
- pitch in 40..55 degrees.

It does **not** do:

- SDK strict IK;
- joint-limit/path collision check;
- TCP/hand-eye transform;
- motion authorization.

Next: exact SDK IK / collision filtering. Local host has no callable ArmPi
Ultra SDK IK package, so this cannot honestly be marked `STRICT_IK_OK` yet.

## Files

- `input_base_obb.json`: demo base-frame OBB and assumptions.
- `candidates.json`: full candidate set with `ik_status=NOT_EVALUATED`.
- `summary.json`: compact counts and candidates.
