# Operation contract

## User responsibilities

- Keep robot and scene physically stable before any live trial.
- Remain able to intervene physically and handle a HOLD state.
- Do not provide credentials in chat or store them in this directory.
- Understand that static read still pauses the original Owner and opens the
  real serial port; it is not zero-side-effect.
- Give separate confirmation for any future motion, descent or gripper action.

## Agent responsibilities

- Work under `/ws/tools/arm_visual_servo_external/` for additive code.
- Do not modify vendor source or production launch files.
- Obtain target only through `/ws/docs/真机/tmp/commands/command_config.py` and
  `ROBOT_SSH_TARGET`; never guess or print target credentials.
- Keep ROS production domain 100; use localhost-only dedicated domains for fake
  ROS tests.
- Require one serial Owner; never run vendor and external Owner concurrently.
- Preserve durable intent-before-send and fail-closed behavior.
- Report synthetic, archived and live evidence separately.

## Static trial boundary

```text
remote target verification
→ fresh boot/process identity
→ original Owner/upstream quiescence and no respawn
→ complete visible fd scan with zero /dev/rrc holders
→ parked external Owner
→ revalidation and one open
→ position reads ID6,5,4,3,2,1 exactly once
→ close receiver/port
→ verify thread exit and fd release
→ stop
```

Forbidden in this trial: motion, approach, descent, close, wrist rotation,
offset, torque, stop command, cache fallback, retry, auto-resume, joint-state
publication and blind reverse.

## Calibration validation boundary

For factory-calibration validation (2026-10-27 plan):

- C0a provenance and C1 68-pose solver audit are offline; no robot contact.
- C0b live effective config, C2 single-pose target check, C3 chain check and
  C4 repeatability are read-only/static; no motion; separate authorization.
- Do not write `hand2cam`, `camera_info`, TF or launch files.
- Do not use `perception_plane_correction_v1.json` or any old offset to pass
  validation.
- A single-pose pass is `SINGLE_POSE_CONSISTENCY_PASS`, not full hand-eye
  validation. Multi-pose, TCP, gripper opening, descent and grasp need separate
  motion authorization.

## HOLD conditions

Identity mismatch, fd gap, CRC/ID mismatch, timeout, partial or uncertain
write, journal/fsync failure, stale image/state, missing target, receiver
close failure, or missing post-action evidence means:

```text
HOLD; no retry; no automatic recovery; manual inspection
```
