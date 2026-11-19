# Remote static Owner protocol status

## Control-plane placement

Control-plane helper belongs on robot **host** as `pi`, outside ArmPiUltra.
Host `/proc` and `/dev/rrc` scope must be checked there. Container-only fd
scan cannot claim whole-host serial ownership. Owner process, once reviewed,
belongs inside ArmPiUltra as `ubuntu` using `/bin/zsh`; its own `/proc` view
is not sufficient as host-wide evidence. `OpenSSHContainerTransport` retains
its historical class name but sends only fixed host helper invocation.


```text
Local coordinator / production_remote_ops
  → OpenSSHContainerTransport (fake runner in offline rehearsal)
  → remote_control_helper (control plane; persistent session state)
  → injected HostOps (fake only today)
  → owner_socket_rpc
  → FakeSocketOwner (regular-file bus, local thread only)
```

Control-plane actions fixed:

```text
verify_target
observe_original_owner
quiesce_original_and_upstream
verify_global_fd_clear
launch_external_parked
authorize_external_open
observe_external_owner
read_position_once
close_external_and_verify
```

Owner-plane actions fixed: `status`, `open`, `read_position_once`, `close`.
Current real `remote_owner_process.py` hard-rejects `open` and `read`; its
unfinished SDK path is not a live hardware entrypoint.

## Completed offline

- `remote_control_helper.py`: one-shot phase machine; fixed request schema,
  session/authorization binding, fsynced attempt marker before open and each
  read, latched HOLD, close path despite read fault.
- `host_observation_service.py`: long-lived borrowed ledger lock + pidfd
  observation via private Unix socket in local fake regular-file rehearsal;
  exact local peer UID check is not operator authentication. Real `/dev/rrc`
  leases denied; 30-second lifetime cap; no stop/launch/open/read methods.
- Production constructors (`build_backend`, `ProductionRemoteAdapter`,
  `build_remote_ops`, `RemoteOpsSSH`, non-synthetic `StaticControlHelper`)
  hard-deny even caller-supplied claims. No production HostOps is installed.
- `owner_socket_rpc.py`: bounded one-shot Unix-socket call, fixed action list.
- `fake_remote_control_chain.py`: real local Unix socket + regular fake bus,
  fake SSH runner (no executable launched), fake HostOps.
- `run_fake_remote_control_acceptance.py`: normal, first read fault, fd scan
  gap and close-evidence gap; no physical serial or network access.

## Still missing for production

- Reviewed HostOps: boot/process identity, quiescence/no-respawn, global fd
  scope, parked child process and authenticated permission to open.
- Approved deployment of exact helper/Owner/SDK hashes on host/container.
- Fixed administrator-controlled bus ledger and operator authentication.
- Real Owner startup/teardown and real process/fd exit evidence.
- Electrical RTS/DTR behavior verification; protocol has no transaction ID.

Fake success is **not** `STATIC_READ_PASSED`. Never route a real serial-open
request to FakeHostOps, FakeSocketOwner, or an Owner socket without independent
runtime authorization and review.
