# Runtime boundary

Current status: offline/fake validation. Earlier read-only host SSH evidence
is separate and does not confer static-read permission. No real `/dev/rrc`
open, hardware read, motion, or production deployment is implied by tests.

## Static read scope

A separately authorized static trial means:

```text
quiesce original Owner and upstream
→ verify no respawn
→ verify complete visible fd scan, zero /dev/rrc owners
→ start external Owner parked
→ revalidate process instance and session
→ open /dev/rrc once
→ read ID6,5,4,3,2,1 position once each
→ close receiver and port
→ verify thread exit and fd release
→ stop
```

No offset, motion, gripper, wrist, stop, torque, joint-state publication,
retry, cache fallback, or automatic recovery.

## Remote protocol status

- `arm_visual_servo_external.remote.openssh_transport`: transport implementation, import/construct side-effect free.
- `arm_visual_servo_external.remote.production_remote_ops`: hard-denied production constructor; no installed HostOps provider.
- `arm_visual_servo_external.remote.remote_control_helper`: synthetic FakeHostOps only; non-synthetic construction denied.
- `arm_visual_servo_external.remote.host_observation_service`: long-lived local fake-regular-file, read-only socket rehearsal; real `/dev/rrc` lease denied.
- `arm_visual_servo_external.remote.remote_owner_process`: partial Owner-side process.
- `arm_visual_servo_external.remote.remote_owner_rpc`: Owner socket forwarding helper.
- `remote_protocol.md`: fixed fake control/Owner action split and missing
  authenticated production handover documented.
- Production end-to-end launcher: not ready.

## Failure policy

Any identity mismatch, fd scan gap, CRC/ID mismatch, timeout, partial write,
uncertain send, log/fsync failure, thread close failure, or stale evidence:

```text
HOLD; no retry; no auto-resume; manual inspection
```
