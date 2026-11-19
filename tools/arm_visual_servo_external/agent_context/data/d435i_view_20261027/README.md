# D435i adjusted-view baseline 2026-10-27

Status: `OFFLINE_VIEW_BASELINE_ONLY`  
Robot contacted: no. Motion sent: no. Base transform: none.

## Why

User adjusted the D435i oblique view. This baseline checks whether the new view
is usable for the red block and whether depth recovery is still a global blocker.

## Capture

```text
HTML: /ws/docs/真机/tmp/data/d435i_raw_cloud_20261027_101859.html
Data: /ws/docs/真机/tmp/data/d435i_raw_cloud_20261027_101859/
```

Source: aligned depth + color reconstruction, 848×480, frame
`camera_color_optical_frame`. The raw `/camera/camera/depth/color/points` topic
exists (~25 Hz, ~166k points, `camera_depth_optical_frame`) but blind OBB on that
topic was less stable; do not mix the two frames.

## Result

```text
valid depth:            336,347 / 407,040 = 82.6%
red valid depth:        89.2%
red median depth:       239 mm
red cluster:            6,399 points
OBB:                    32.2 × 28.1 × 30.0 mm
quality_flags:          []
top center (camera):    [-0.0094, 0.0012, 0.2425] m
```

Four-frame repeat:

```text
top-center std:         0.37 / 0.15 / 0.45 mm
top-center range:       1.02 / 0.36 / 1.27 mm
long side mean/std:     33.08 / 0.63 mm
short side mean/std:    26.75 / 0.97 mm
height mean/std:        29.33 / 0.85 mm
```

## Target selection

`object_geometry.select_target_row` projects each OBB top face into the image.
A pixel seed inside a projected top face selects it; a ROI selects by projected
top overlap. Out-of-target seeds return `TARGET_NOT_FOUND`.

```text
--target-roi 340 235 460 360
→ cluster 2, 6,340 pts, 32.3 × 28.0 × 29.7 mm, flags [], overlap 1.0

--target-seed 405 265
→ cluster 2, seed_inside=true, distance 1.19 px

--target-seed 10 10 --target-max-distance-px 10
→ TARGET_NOT_FOUND, rc=2

--target-seed 402 298  (front-face center, not top)
→ cluster 2, seed_nearest, distance 34.3 px, warning; prefer a top-face seed
```

## Findings

1. Adjusted view is stable for the red block. Top-center repeatability is ~1 mm,
   good enough for local side verification and OBB width/height checks.
2. Red block has no sparse/short-side flags. The 32 mm long side is edge spread
   against a 28 mm cube; use width + 3–5 mm margin, not 32 mm as truth.
3. Blind `select=best` picks a ~77 mm tall arm/power-strip cluster. Production
   must use red mask/ROI or explicit target seed; global best is not safe.
4. D435i stays camera-frame only. No base transform, no absolute grasp pose.
5. Depth recovery is no longer a global blocker for this red-block view.
   Sparse Aurora targets still need target-specific reobserve/fallback.

## Next

1. Add target seed/ROI to OBB selection; freeze the current view as offline
   fixture.
2. Phase 2 offline: analytic top-down candidates + 5-DOF IK/collision/opening
   filter; no motion.
3. Keep D435i for side/local verification; use Aurora top-down for base-frame
   global OBB.
4. Do not enable multi-frame by default; only test it if a specific target is
   sparse.

## Files

- `summary.json`: metrics and repeatability.
- `obb_red.json`: selected red-block OBB.
- `obb_red_overlay.png`: OBB top rectangle on RGB.
- `color.png`, `depth_preview.png`: visual checks.
- `repeat_obb.json`: four per-frame OBB rows.
