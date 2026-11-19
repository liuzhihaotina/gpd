# CW15 depth-source audit

This diagnostic concerns the red cube at the operator-reported clockwise 15°
placement. No servo commands were sent. Camera-only A/B/A tests completed and
restored all recorded ROS camera parameters to their starting values.

## Corrected conclusions

- The saved `_raw.pcd` files are unfiltered **driver-published registered clouds**.
  They bypass bridge PCL filters, but do not bypass vendor SDK processing.
- `/depth_cam/depth/image_raw` is a ROS topic name. Driver setup calls SDK
  `FilterOutRangeDepthMap`, `SetRemoveFilterSize`, `DepthCorrection`, and
  `SwitchAlignedMode` before publication. It is not necessarily sensor-native,
  unprocessed depth.
- Current RGB, depth, cloud and CameraInfo headers share exactly the same stamp
  (`1792155519.276000000`). This rules out mismatched published header stamps in
  this capture, but does not independently prove sensor exposure timing.
- 191068 nonzero depth pixels match 191068 cloud points in raster order. Their
  maximum axial-Z difference is approximately 1e-8 m. RGB pinhole intrinsics
  reproject cloud points back to depth pixels with RMS ≈1.3e-5 px. Using the
  depth CameraInfo intrinsics gives median error ≈13 px.
- Consequently the existing direct RGB-grid projection is supported in the
  tested aligned mode. Applying another depth-to-RGB extrinsic transform moves
  support-plane points into the RGB object mask; more mask hits are not evidence
  of recovered object points. Earlier claims of a demonstrated registration
  fault were premature.
- Existing `sample_online_red_object_pose.py` still uses a supplied/default
  object height of 28 mm to select points within ±4 mm and intersect the RGB ray.
  `registered_top_depth` means registered depth validated this expected height;
  it does **not** mean the current pipeline independently estimated unknown
  object height. Earlier explanations claiming otherwise were incorrect.

## Common offline comparison

Both files were analyzed with the same direct RGB projection and robust support
plane fitting. Elevation detection uses >5 mm above the fitted plane, without a
28 mm object-height prior. Historical placement/view differs, so this is not a
controlled same-location orientation test.

| Metric | Historical unfiltered registered cloud | Current exact-stamp registered cloud |
|---|---:|---:|
| Points | 139170 | 191068 |
| Red RGB pixels | 6918 | 6856 |
| Cloud points in red mask | 166 | 34 |
| Red points >5 mm above support | 166 | 0 |
| Whole-cloud points >5 mm above support | 4253 | 0 |
| Red-point height median | 29.33 mm | -0.66 mm |
| Plane inlier RMS | 0.93 mm | 0.50 mm |
| Maximum whole-cloud elevation | 30.06 mm | 2.92 mm |

Sources:

- `../data/aurora930_1791375733_092000000_raw.pcd` and matching PNG.
- `../data/strict_capture_cw15/cloud.pcd`, `rgb.png`, `depth_mm.png`, `report.json`.
- Comparison graphic: `../data/cw15_depth_audit/comparison.png`.
- Numeric results: `../data/cw15_depth_audit/comparison.json`.

The current depth image already contains zeros at most red-mask pixels.
The cloud reproduces those missing measurements; downstream PCL filtering and
point-cloud projection cannot recover an object surface absent from the depth
image. This does not establish whether the sensor measurement or another SDK
operation caused that absence.

## Single-parameter A/B/A tests at unchanged placement

Each phase recorded 6 exact-stamp RGB/depth/cloud frames and home servo feedback.
Neither elevated-point detection nor height histograms use a 28 mm prior.

| Test phase | Red-depth coverage median | Whole-cloud points >5 mm |
|---|---:|---:|
| Minimum depth 150 mm | 0.629% | 0 in all 6 frames |
| Minimum depth 100 mm | 0.649% | 0 in all 6 frames |
| Minimum depth restored 150 mm | 0.665% | 0 in all 6 frames |
| Component threshold 110 | 0.627% | 0 in all 6 frames |
| Component threshold 30 | 0.577% | 0 in all 6 frames |
| Component threshold restored 110 | 0.629% | 0 in all 6 frames |

Parameter dumps confirm only the requested parameter changed in each test.
Restored dumps match the initial dumps exactly. Aligned mode and correction
remained true. Both tests left the minimum valid axial depth at 171 mm; neither
recovered the missing surface.

Artifacts:

- `../data/minimum_depth_ab_20261016_144903/`
- `../data/threshold_size_ab_20261016_145236/`

Earlier correction-off testing also did not demonstrate recovery. It measured
coverage, not independent object height; coverage alone is insufficient evidence.

## Remaining uncertainty and next discriminating experiment

The evidence supports missing object-surface depth upstream of bridge PCL,
with no recovery from the two tested SDK filters. It does not prove permanent
camera hardware failure, material failure, or an SDK registration bug.

A useful next controlled experiment keeps camera, cube position, and angle
fixed and changes only the visible top-surface response with a small removable
matte white patch. Keep red side regions visible. Compare independent elevated
point counts inside a fixed pre-recorded ROI and across the whole cloud, not
only the changed red mask. Preserve before/after raw frames. Recovery supports
surface-response/measurement sensitivity; no recovery requires further SDK,
exposure, illumination, and distance investigation. This patch is a diagnostic
intervention, not a requirement for the eventual product.

## Matte-white top-surface diagnostic

A small, loose A4-paper patch was placed on the cube top. Its curled edges
change the surface geometry, so this is a sensor-response diagnostic only.
The eight-frame synchronized audit used no object-height prior and sent no
servo command. The red mask no longer covered the top, so red-ROI counts are
not comparable in this phase. The whole-cloud elevation result was useful:

- 304--326 points per frame were more than 5 mm above the fitted support plane.
- The first synchronized frame had 306 elevated points, all in one connected
  3D component.
- Elevation percentiles were 28.80, 30.18, and 31.00 mm (min/median/max).
- Component bounds were approximately 11.6 x 4.9 x 2.0 mm in XYZ.
- Its RGB projection was x=377..408, y=307..321; projected RGB values were
  gray/white, not background red.
- Raw depth minimum changed from 171 mm before the patch to 155 mm with it.
- Support-plane RMS stayed about 0.53 mm; home feedback stayed exact.

This shows the current camera/SDK chain can return a coherent elevated surface
when the visible top response changes. It supports a material/measurement
response problem for the red top under this placement. The curled paper cannot
calibrate cube height, cube center, or final grasp geometry.

Remove the patch before any production or grasp test. A follow-up with the
same paper pressed flatter produced 8/8 synchronized frames, still without an
object-height prior. It returned 57--88 whole-cloud points above 5 mm per frame
instead of 304--326 with the earlier curled patch. The first frame's 78 points
formed one connected component, with heights 29.65--30.83 mm and approximate
XYZ bounds 2.4 x 3.8 x 1.0 mm. Thus the elevated points remain coherent, but
paper pose/occlusion changes coverage substantially. The paper result is a
surface-response diagnostic, not a cube-center or cube-height calibration.

The next diagnostic, if needed, should use a small flat matte patch with its
edges held down while leaving a visible red side. Compare whole-cloud elevated
clusters, then remove it and verify the camera returns to the prior state. Do
not use the patch result as an autonomous object-height model.

## Unknown-height CCW15 diagnostic

After removing the paper, the block was manually placed approximately at
counterclockwise 15 degrees without millimeter grid control. Eight synchronized
frames produced 1686--1793 red points above 5 mm and red-height medians around
29.65--29.68 mm. No object-height prior was used. The first run estimated
29.81 mm height with 1790 top points and 0.45 mm top-plane RMS.

A repeat run serialized the exact home FK with the synchronized sample. It
estimated 29.81 mm again with 1443 top points and 0.45 mm top-plane RMS. The
corrected base center was approximately `[118.53,-11.66]` mm. A read-only
manual +15 degree pitch-66 plan had complete strict IK, ID2=444, and minimum
joint margin 67 pulse. It remains rejected for execution because ID2 is below
prior observed success range, direction is manually supplied, and the pitch-66
contact-height profile is validated only for the 28 mm sample.

### Subsequent supervised execution

A fresh eight-frame acquisition with captured home FK was used for the actual
supervised experiment. Source: `../data/red_ccw15_exec_diag_20261017_010443/`.
The estimate was 29.794 mm, with 1539 surface points and 0.444 mm plane RMS;
corrected base XY was `[118.449,-11.622]` mm. Operator supplied the approximate
CCW15 direction. No known-height fallback was used.

The experimental executor sent feedback-checked stages:

- Transfer `[458,496,772,126,444]`; operator measured tip clearance 75/74 mm.
- Near/lift `[458,516,890,223,444]`, FK z=39.687 mm.
- Grasp/place `[458,511,933,272,444]`, FK z=20.115 mm. Operator measured
  tip clearance 22/23 mm, no object displacement, and no contact.
- ID1=550 close, lift by FK 19.572 mm; operator confirmed stable pickup.
- Place, ID1=300 open, retreat, and home completed with matching servo feedback.
  Final ID6..1=`[500,600,825,110,500,300]`.

This is a supervised pickup success with independently estimated height used
in localization, but NOT validation of general unknown-height grasping. The
66 degree planner retained the empirical fixed `z=80/40/20/40` profile; measured
height did not independently determine the contact Z. The RGB-center ray is
also a provisional center estimate, not independent object-center truth.

The earlier read-only diagnostic files remain non-executable evidence. The
successful experiment does not authorize automatic execution of arbitrary
heights, direction estimation, or known-height fallback. Height-dependent
contact planning, object-associated surface selection, and independent height
and center validation remain required.

## Return to clockwise depth-loss investigation

At the operator's request, height-model work was paused. A fresh read-only
baseline was acquired after the completed grasp/return cycle, without moving
the arm, estimating object height, or changing camera parameters. Its current
orientation has not been independently measured. Artifacts are in
`../data/rotation_current_baseline_20261017_035452/`.

Eight frames had exact home feedback and no sampling errors. Red depth
coverage ranged from 24.82% to 27.29%; elevated red surface candidate counts
were 1656--1807. These counts use a 5 mm support-plane separation threshold,
not an object-height estimate or a known 28 mm selection window.

The first frame's red silhouette centroid was `[410.57,321.50]` px, versus
`[380.81,288.69]` px in the old CW15 missing-depth capture: a 44.30 px
separation. It also differed by 8.34 px from the median centroid of the
previous CCW15 execution capture. A silhouette centroid is view/rotation
dependent and is not the physical rotation center, so these numbers establish
image-placement differences rather than precise translations in millimeters.
See `position_comparison.png` and `position_comparison.json` in the baseline
directory.

Next acquisition requires the operator to rotate the block about its current
center to approximately CW15 without changing the camera or illumination.
Compare its silhouette position and depth coverage with this baseline, then
return to the initial orientation for an A/B/A check. If CW15 retains depth at
the current location, the old failure is not explained by rotation direction
alone. If depth disappears and returns on reversal, investigate view/surface
response under a substantially better controlled placement. No grasp should
be attempted on a sample lacking valid object surface depth.

### Fresh operator-reported CW15 reproduction

Artifacts: `../data/rotation_cw15_same_area_20261017_041124/`.
Eight synchronized frames completed without errors at exact home. Median red
coverage was 0.1255%; red elevated-point counts were `[0,0,0,0,0,28,0,0]`.
Whole-cloud elevated counts were identical. Thus surface depth loss recurred,
with one small intermittent return rather than an absolute absence in all
frames. No object-height estimation, parameter changes, or motion occurred.

Median silhouette centroid changed from `[410.263,321.481]` px in the baseline
to `[381.922,293.548]` px, a 39.79 px separation. The paired images also show
changed protractor placement; this was not a demonstrated fixed-position
rotation test. Neither this centroid difference nor background changes alone
provide a calibrated physical translation or prove which scene element moved.

Next isolate orientation at the current failing location: keep camera,
lighting, protractor, and cube center fixed as closely as practical, and rotate
only the cube back to approximately CCW15. Capture and compare position before
interpreting recovery; then return to CW15 at that same location if useful.
This tests whether the previously successful orientation also loses depth in
the current failing area, without requiring manually measured millimeters.

### Current-position IR and unaligned-depth analysis

An exact-stamp RGB/IR/depth audit at the CW15 position found red-mask depth
coverage only 0.145--0.210% across eight frames. IR values for missing pixels
overlapped valid-pixel values; missing depth was not explained by a simple IR
darkness or saturation threshold. The full depth image remained about 74.6%
valid, while the object bounding box had about 11.2% valid depth. Same-column
background above the object was 95.1% valid; adjacent background was 73.3%
(left) and 99.6% (right). The hole follows the object surface.

A temporary `align_mode=false` test at the same position increased raw-depth
points projected into the RGB red mask to about 30%, compared with about 14%
under the device-extrinsic projection of the aligned stream. This did not
recover the object surface. A saved false-alignment frame had 1981 projected
red-mask points, but support-plane fitting gave signed heights from -2.18 to
+1.37 mm, median -0.14 mm, and zero points above support by 5 mm. The plotted
points lie on the left and bottom edges and are support/background points
projected into the red silhouette. The camera was restored to
`align_mode=true`, `threshold_size=110`; no servo command was sent.

Therefore current evidence separates failure stages: RGB sees the cube;
background depth and timestamps work; driver/PCL does not create the hole; and
changing alignment only changes where background points land. CW orientation
currently causes SDK/camera depth measurement to return almost no cube surface
for this view. The strongest mechanism hypothesis is view-dependent active
stereo/structured-light correspondence failure on the cube surface, potentially
from surface reflectance, low texture, occlusion, or triangulation geometry.
It remains a mechanism hypothesis, not a confirmed hardware fault.
