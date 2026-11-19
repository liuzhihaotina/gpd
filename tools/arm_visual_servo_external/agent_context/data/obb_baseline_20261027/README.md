# OBB baseline 2026-10-27

Status: `OFFLINE_BASELINE_ONLY`  
Robot contacted: no. SSH: no. Motion: no. Matrix written: no.  
Regression: 395 tests passed.

## Method

```text
PCD XYZ
→ RANSAC support plane (normal oriented toward camera)
→ height band above plane
→ voxel connected clusters
→ 2D convex hull / min-area rectangle on the plane
→ OBB: center, top center, long/short axes, long/short sides, height, yaw
```

Code:

- `src/arm_visual_servo_external/vision/object_geometry.py`
- `src/arm_visual_servo_external/tools/audit/obb_baseline.py`
- `src/arm_visual_servo_external/tools/audit/obb_overlay.py`
- `tests/test_object_geometry.py` (synthetic plane/box, rotated rectangle, padded binary PCD)

OBB is in the PCD cloud frame. It is **not** a robot pose, grasp plan or motion
authorization.

## Reproduce

```bash
cd /ws/tools/arm_visual_servo_external
PYTHONPATH=src python3 -m arm_visual_servo_external.tools.audit.obb_baseline \
  /ws/aurora930_ros2_pcd_bridge/pcd/aurora930_1790344766_778000000.pcd \
  /ws/docs/真机/tmp/data/aurora930_1791375733_092000000_raw.pcd \
  /ws/docs/真机/tmp/data/aurora930_1790821974_406000000_raw.pcd \
  --output-dir agent_context/data/obb_baseline_20261027 \
  --max-object-size 0.08 --max-height 0.08 --voxel 0.012 \
  --min-points 20 --min-height 0.004 --selection-min-height 0.008
```

Overlay:

```bash
PYTHONPATH=src python3 -m arm_visual_servo_external.tools.audit.obb_overlay \
  --result ...json --image ...png --output ...overlay.png
```

## Results

| PCD | Status | Points | Observed OBB | Flags |
|---|---|---:|---|---|
| `aurora930_1790344766_778000000.pcd` | `NO_OBJECT` | - | - | red block depth absent; rejected |
| `aurora930_1791375733_092000000_raw.pcd` | `OK` | 166 | 6.3 × 5.3 × 28.6 mm | `sparse_points_lt_300`, `short_side_lt_8mm` |
| `aurora930_1790821974_406000000_raw.pcd` | `OK` | 2717 | 28.8 × 26.8 × 28.6 mm | none |

Overlays:

- `aurora930_1791375733_092000000_raw_overlay.png`: small top patch on red block; **width unusable**.
- `aurora930_1790821974_406000000_raw_overlay.png`: full top rectangle on red block.

## Findings

1. OBB geometry works when object depth is present. The clean PCD gives a
   28.8 × 26.8 × 28.6 mm box aligned to the red block.
2. Red block depth is often a sparse top patch (166 points, 6.3 × 5.3 mm in one
   PCD). OBB must expose `quality_flags`; a 5–6 mm short side must not become a
   grasp width.
3. One PCD has no object-height cluster at all; `NO_OBJECT` is the correct
   result, not a table/gripper cluster.
4. Previous sign bug: plane normal was oriented +Z (into scene), making the red
   block height negative and selecting table texture. Fixed by orienting normal
   toward the camera origin and using `n·p + d`.
5. Large table-texture clusters can outrank sparse objects if scored by area.
   Selection now uses `height × (1 + 0.05·sqrt(points))`; table lace does not win.
6. Height is observed top height above the support plane; it is not necessarily
   full physical object height when sides are missing.

## Next

1. Add target seed/ROI to OBB selection; do not use global `best` as target.
2. Feed only `quality_flags=[]` OBBs into candidate generation; sparse OBBs
   require reobserve/known-height mode.
3. Build analytic top-down candidates + 5-DOF IK filter offline.
4. Depth recovery is target-specific: use D435i local view / reobserve only when
   the selected target is sparse; do not default to multi-frame.
5. No robot motion until that offline candidate set is reviewed.

## Files

- `summary.json`: machine-readable run summary.
- `run.log`: CLI output.
- Individual `*.json`: per-PCD plane, clusters, selected OBB.
- `*_overlay.png`: projected top rectangle on source RGB.
