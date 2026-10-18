# Trial 13: supervised pitch-66 near-base grasp

## Outcome

Operator confirmed block rose with gripper, was placed back, and arm returned home.
Six supervised 28 mm red-block grasps now succeeded, including one at a
new paper-supported position outside the original 5 mm local neighborhood and
two manually rotated-direction trials. This does not calibrate arbitrary
orientations or unattended execution.

## Evidence

- Fresh home RGB-D: `data/grasp_trial_13_pitch66_fresh_pose.json`, 10/10 valid;
  registered top depth, 28 mm red block, stable home FK.
- Corrected base XY: `[0.12395905, -0.00295474]` m.
- Original 35..55.2 degree planner returned no complete strict-IK path: at
  55.2 degrees, low grasp IK returned `pulse=[]`.
- Fixed 66-degree IK had solutions at FK z=80, 40, 20 mm. Observation pulse
  `[473,482,757,125,530]`; near `[473,502,877,224,530]`; grasp
  `[473,497,920,272,530]`; lift reused near. ID1=300 open, 550 close.
- Operator measured equal fingertip heights: 76 mm above table at z=80 mm,
  23 mm above table at grasp z=20 mm. No table or base contact.
- User reported gripper appeared about 5 mm right and 5 mm forward of block
  center; nevertheless block lifted successfully. No XY pulse adjustment.
- Feedback/FK reached every commanded stage. Close -> lift20 -> place -> open
  -> retreat -> home completed; final ID6..1=`[500,600,825,110,500,300]`.

## After Placement

Home RGB-D `data/trial13_pitch66_post_pose.json` gave corrected XY
`[0.12309214,-0.00674620]` m, 3.89 mm from pre-grasp center. RGB silhouette
changed and its PCA yaw changed about 16 degrees. This shows block position or
orientation changed during grasp/replacement; it does not diagnose when or why.
`data/trial13_pitch66_post_grid_plan.json` has complete strict IK at 66 degrees,
but is explicitly rejected as physically unverified at this new center.

## Second Camera-Driven Trial

After visually returning the block near trial 13, fresh home RGB-D collected
10/10 valid frames with registered top depth. Corrected base XY was
`[0.12411347,0.00197988]` m, 4.94 mm from the original successful center.
Operator confirmed approximately the same physical block orientation. The
pitch-66 plan recomputed ID2=540; all four stages passed strict IK.

Feedback-checked stages used newly computed pulses, not fixed trial-13 pulses:

- Transfer z=80 mm: `[482,482,757,125,540]`, fingertip clearance 76 mm.
- Near z=40 mm: `[482,502,876,224,540]`.
- Grasp z=20 mm: `[482,497,920,272,540]`, fingertips 24/23 mm above table;
  block remained between fingers without table contact or displacement.
- Close ID1=550; lift to near pulse, FK z 19.515 -> 40.198 mm. Operator
  confirmed block rose stably with gripper.
- Place -> ID1=300 -> retreat -> home succeeded. Final servo 6..1 was
  `[500,600,825,110,500,300]`.

Plan: `data/trial13_approx_pitch66_plan.json`. Perception: `data/trial13_approx_pose.json`.
Current automatic gate still rejects pitch66; this trial used explicit
one-stage supervised execution with observed finger clearance.

After placement, another 10/10 valid home RGB-D sample with registered top
depth gave corrected center `[0.12378227,-0.00190665]` m. Relative to the
second trial's pre-grasp center, displacement was `[-0.33,-3.89]` mm in base
XY (3.90 mm norm); diagnostic silhouette yaw changed about 12.7 degrees.
Files: `data/trial13_repeat_post_pose.json` and
`data/trial13_repeat_post_base.json`. These are placement changes, not an
independent measurement of gripper-to-object alignment during grasp.

## Third Camera-Driven Trial

After the block was moved again, fresh home RGB-D collected 9 valid frames
with registered top depth. Corrected base XY was approximately
`[0.12428669,-0.00160555]` m, 1.39 mm from the original successful center.
The diagnostic silhouette axis was about 82.4 degrees with low temporal MAD;
the operator confirmed approximately the same physical orientation.

The refreshed pitch-66 plan recomputed ID2=532 and all four stages passed
strict IK with minimum joint margin 81 pulse. The first transfer attempt was
correctly rejected because the earlier sample was 17.7 minutes old; no servo
command was sent. A fresh sample and plan were then used.

Feedback-checked stages used the refreshed plan:

- Transfer z≈80 mm: `[475,481,757,125,532]`; operator measured fingertip
  clearance 82/81 mm and confirmed no interference.
- Near z≈40 mm: `[475,501,876,224,532]`.
- Grasp z≈20 mm: `[475,497,919,272,532]`; operator measured both fingertips
  24 mm above table and confirmed no displacement or contact.
- Close ID1=550; lift to near pulse, FK z 20.214 -> 39.493 mm. Operator
  confirmed the block rose stably with the gripper.
- Place -> ID1=300 -> retreat -> home succeeded. Final servo 6..1 was
  `[500,600,825,110,500,300]`.

Plan: `data/trial13_moved_refresh_pitch66_plan.json`. Perception:
`data/trial13_moved_refresh_pose.json`. This third result supports local
repeatability of the supervised 66-degree staging profile. It does not prove
arbitrary orientation handling, automatic grasp verification, or a fixed
5 mm correction.

## Fourth Position-Baseline Trial

The block was placed on the same printed-angle paper at a new center
approximately `[0.11835506,-0.00504039]` m, about 6.0 mm from the original
trial-13 center. The paper-supported home RGB-D sample was 10/10 valid with
registered top depth, at least 701 top points per accepted frame, and table
RMS below 0.52 mm. The block was approximately at the reference direction,
with a small manual residual rotation.

The experimental pitch-66 plan recomputed ID2=524. All four stages passed
strict IK with minimum joint margin 67 pulse. Feedback-checked transfer,
near, grasp, close, lift, place, open, retreat, and home completed. At grasp,
the operator measured both fingertips 22/23 mm above the paper and reported
about 5 mm rightward gripper-center visual error; the block was not displaced
and later rose stably with the gripper. Final servo 6..1 was
`[500,600,825,110,500,300]`.

Plan: `data/current_paper0_pitch66_plan.json`. Perception:
`data/current_paper_pose.json`. This validates one additional position for
the supervised 66-degree staging profile. The printed paper changes the
support surface, so it is not a calibration point for the bare-table height.

## Fifth Direction Trial

The block was then manually rotated approximately 15 degrees counterclockwise
on the printed-angle paper and moved forward by an uncertain amount. Fresh
home RGB-D measured corrected center approximately
`[0.13232829,-0.00303971]` m, about 18.9 mm forward from the prior sampled
center. Seven frames were accepted with registered top depth; minimum top
point count was 56 and table RMS was below 0.51 mm. The RGB PCA axis jumped by
about 64 degrees, so it was retained as diagnostic only; the paper supplied
the manual direction truth.

The direction experiment used manual offset `+15 degrees`, based on the
validated sign convention ID2 decrease = viewed counterclockwise. The
recomputed pitch-66 plan gave ID2=465, all four stages strict-IK valid, and
minimum joint margin 99 pulse. Transfer, near, grasp, close, lift, place, open,
retreat, and home completed. At grasp, the operator measured fingertips
22/26 mm above the paper, with no displacement or contact. The operator
confirmed the block rose stably. Final servo 6..1 was
`[500,600,825,110,500,300]`.

Plan: `data/trial13_rot15_forward_pitch66_plan.json`. Perception:
`data/trial13_rot15_forward_pose.json`. This is a successful supervised trial
of a manually supplied direction offset at a new position. It does not prove
that PCA direction is correct, that arbitrary orientation is automated, or
that the paper-supported height model transfers to a bare table.

## Sixth Direction Trial

The block was then manually rotated approximately 30 degrees counterclockwise
on the same ordinary A4 paper. Fresh sampling initially collected too few
accepted depth frames; a 20-frame retry produced 5 accepted frames with
registered top depth. The converter was corrected to compute depth quality from
accepted frames only, excluding retained rejected frames. Median accepted
quality was 117 top points and red-depth fraction 0.0215. Corrected center was
approximately `[0.13425215,-0.00031954]` m.

The manual `+30 degrees` direction plan computed ID2=404, below the previous
observed-success range 452..698, but all four stages passed strict IK with
minimum joint margin 103 pulse. This was explicitly allowed only through the
supervised experimental gate. Transfer, near, grasp, close, lift, place, open,
retreat, and home completed. At grasp, the operator measured fingertips
22/26 mm above the paper, with no displacement or contact. The operator
confirmed stable lift. Final servo 6..1 was
`[500,600,825,110,500,300]`.

Plan: `data/trial13_rot30_retry_pitch66_plan.json`. Perception:
`data/trial13_rot30_retry_pose.json`. This validates one manually supplied
30-degree direction at a new position, including ID2 outside prior success
range. It does not validate visual angle estimation, arbitrary directions, or
bare-table height transfer.

## Safety Incident And Mandatory Placement Rule

2026-10-18: D435i CW15 autonomous script incorrectly executed `lift -> retreat -> home -> release`, omitting the place descent. The object was released from height and fell. This is an execution safety incident. Current robot state was later confirmed home, ID1 open, no held object.

Mandatory sequence for every future grasp:

```text
high -> near -> grasp -> close -> lift -> retreat/high
-> place/grasp height -> release -> near/high -> home
```

Forbidden sequence:

```text
lift -> home -> release
```

`home` stage must require ID1 already open. Autonomous scripts must statically assert `place < release < home` before publishing any servo command. Place and release must be separate feedback-checked stages. Existing autonomous script was corrected; no rerun until object placement and full sequence are validated.

## Scope And Unknowns

Planner pitch-66 strategy applies only to known 28 mm block, reference
orientation, and a diagnostic 5 mm radius around pre-grasp trial 13. A 1 mm
radius only marks proximity to original successful sample. Every local
pitch-66 plan still requires supervised confirmation, including that same
center. This is not a measured safe workspace boundary.

FK pulse placement error at first z=20 mm trial was <0.4 mm in XY, but visual
gripper-to-block center difference cannot be assigned to either perception or
TCP from these two trials. Plane correction hold-out points did not include this near-base
XY; 66-degree gripper center and fingertip geometry were not independently
calibrated. Sparse top-point centroid is not a physical block-center truth.
Do not encode a fixed 5 mm XY offset.

## Planner Integration And Next Supervised Repeat

The local planner now tries pitch 66 only within 5 mm of the trial-13 pre-grasp
center and only for the known 28 mm block/reference orientation. It uses this
staging profile verified in two trials: FK z=80/40/20/40 mm. Inside 1 mm the reference
sample is marked as close to the physical evidence; anywhere within 5 mm
remains a diagnostic candidate, NOT an automatically accepted plan.
`test_trial13_near_base.py` checks original reference, post-placement move,
and unaffected trial-12 plan.

Post-placement XY is 3.89 mm away. A read-only strict IK replan at that XY
succeeded (ID2=522, minimum pulse margin 78), but its automatic gate rejects
missing supervised confirmation. It does not validate a rotated block; the RGB
silhouette direction changed by about 16 degrees during replacement.

Only for another supervised trial after confirming current physical block
orientation matches successful trial 13:

1. At home, run a NEW online 10-frame perception/plan with a unique name and
   `--reference-orientation-confirmed`. Require registered top depth and
   read-only strict IK for the pitch-66 candidate. Do not use historical
   `trial13_pitch66_post_perceived_plan.json` for execution.
2. Run `execute_perceived_grasp_staged.py` one stage at a time with
   `--supervised-near-base --confirm-current-reference-orientation`. Omit
   `--execute` first for preflight. It does not remove frame, FK, strict IK,
   joint-margin, feedback, or object-height checks. It permits only the single
   local supervised-confirmation reason and requires a fresh home sample for
   the initial transfer stage.
3. Inspect XY/direction and finger clearance before grasp and close. Do not
   widen the near-base scope on one more successful lift alone. Measure the
   ~5 mm visual offset independently; do not add a fixed XY offset.

Arbitrary rotated block orientation remains unsolved.
