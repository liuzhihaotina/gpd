# Trial 13: supervised pitch-66 near-base grasp

## Outcome

Operator confirmed block rose with gripper, was placed back, and arm returned home.
Two supervised 28 mm red-block grasps now succeeded at distinct nearby
perceived centers. This does not calibrate all near-base placements or
arbitrary orientations.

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
