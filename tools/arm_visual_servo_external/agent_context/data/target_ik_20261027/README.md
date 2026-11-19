# Target strict-IK probe, 2026-10-27

Read-only / synthetic target coordinates. No robot motion, no servo publish.

## Input assumption

- User placed red block with its center about 5.5 cm beyond the base front edge.
- Manual base target: `X=0.200 m`, `Y=0.000 m`.
- Table z from archived base chain: `0.038568 m`; block 28 mm; top z `0.066568 m`.
- OBB 28 x 28 x 28 mm; OBB yaw 0; empirical `END_TCP_M`
  `[-0.0407363218, 0.00908331415, -0.03106667297]`.
- `pitch` 40/45/50/55, pregrasp clearances 30/45/60 mm, 80-pulse margin.

## Result

- 12 geometry candidates accepted.
- **9/12 strict IK pass**.
- pitch 40, 45, 50: all three pregrasp clearances pass.
- pitch 55: only 30 mm pregrasp passes; 45/60 mm fail pregrasp IK.
- Best grasp margin among all: pitch 55, 30 mm pregrasp (242.78 pulse).
- This is a feasibility probe, not an executable plan: base X/Y are user-reported,
  table z is assumed, TCP is empirical, and ID2/path collision are not connected.

Files:

- `base_obb_target.json`
- `candidates.json`
- `ik.json`

D435i latest frame (target seen, camera frame only):
`/ws/docs/真机/tmp/data/d435i_raw_cloud_20261027_131820.html`
