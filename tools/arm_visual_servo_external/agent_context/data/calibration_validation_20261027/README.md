# Calibration validation 2026-10-27

Status: `C0A_PARTIAL_C1_OFFLINE_WARN`  
Robot contacted: no. SSH connected: no. Motion sent: no. Matrix written: no.

## Files

- `c0a_local_provenance.json`: factory source, hashes, committed/old matrix, camera-chain evidence.
- `c1_factory_solver_audit.json`: vendor/independent solver reproduction, residuals, holdout, LOO, observability.
- `summary.json`: combined status and next step.
- `c1_audit.py`: offline script used for this run (requires `transforms3d`; ran with `PYTHONPATH=/tmp/calibdeps`).

## Key result

- Committed factory matrix is **exactly reproduced** by the vendor solver from the 68-pose `nuw.npz`:
  translation difference ~`6e-13 mm`, rotation difference `0°`.
- But the 68 pose pairs are **not mutually consistent at mm level**:
  - all pairs: median `18.89 mm / 4.80°`; p95 `46.59 mm / 13.00°`
  - 52/16 holdout: median `17.93 mm / 5.06°`
  - leave-one-out: median `19.06 mm / 4.82°`
- Independent quaternion solver differs from committed by `15.63 mm / 5.27°`, with similar residual.
- Old matrix residual on the same file: median `26.41 mm / 7.68°`.
  Factory matrix is relatively better, but still not mm-consistent.
- Root cause not identified. Candidates: hand/camera time alignment, FK/command-cache hand pose, marker moved or multi-session data, AprilTag pose noise/outlier rejection.
- C1 certifies **reproduction only**, not physical accuracy. `deployment_allowed=false`, `c2_required=true`.

## Next

`C0b` live effective configuration read-only, then `C2` static single-pose known-target check.  
No motion; C0b/C2 need separate read-only authorization. Multi-pose hand-eye remains later.

Canonical plan: `../../docs/calibration_validation_plan_20261027.md`.
