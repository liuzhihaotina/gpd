# Home-measured target, 2026-10-27

Aurora at home; red block RGB visible but top depth sparse. Base target was
recovered by backprojecting the red RGB centroid onto the top plane
(table + 28 mm) and applying factory hand-eye + home FK.

```text
top center base   [0.230498, -0.055644, 0.039480] m
table z           ~0.011480 m
center z          ~0.025480 m
```

Candidate id4: pitch 45 deg, 45 mm pregrasp, empirical END_TCP_M.

```text
pregrasp pulses [435.920, 300.836, 588.556, 225.220, 500]
```

Read-only SDK IK: 5/12 candidates passed; executed one supervised pregrasp.
D435i after move showed jaws straddling the red block. No descent, no close.

Files: `base_obb_home.json`, `candidates.json`, `ik.json`.
