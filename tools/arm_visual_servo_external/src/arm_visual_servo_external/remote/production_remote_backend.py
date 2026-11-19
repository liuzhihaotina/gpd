"""Production backend boundary; authenticated runtime not implemented.

Caller-provided reviewer/hash/boolean fields cannot authenticate a process,
loaded module, serial exclusivity or user approval. build_backend() always
fails CLOSED. Offline adapter shape tests are separate from live construction.
"""
from dataclasses import dataclass
from typing import Protocol

from arm_visual_servo_external.remote.production_remote_adapter import LiveCapability


class RemoteOps(Protocol):
    live_capability: bool

    def verify_target(self, env_name, config_path): ...
    def observe_original_owner(self, path): ...
    def quiesce_original_and_upstream(self, original): ...
    def verify_global_fd_clear(self, path): ...
    def launch_external_parked(self, session): ...
    def authorize_external_open(self, authorization): ...
    def observe_external_owner(self, path): ...
    def read_position_once(self, servo_id, sequence): ...
    def close_external_and_verify(self, path): ...


@dataclass(frozen=True)
class BackendReview:
    reviewer_id: str
    review_id: str
    source_hash: str
    approved: bool = False


class ProductionBackendUnavailable(RuntimeError):
    pass


def build_backend(*, ops: RemoteOps, capability: LiveCapability,
                  review: BackendReview):
    """Fail closed: no authenticated long-lived HostOps is installed.

    Caller-supplied hashes, reviewer names and booleans are not attestation.
    Do not wrap any object as a production Owner before a separate trusted
    installer/supervisor with process, fd, ledger and source binding exists.
    """
    raise ProductionBackendUnavailable('HOLD: authenticated_live_backend_not_implemented')


def live_backend_available():
    """Always false in this repository: no RemoteOps provider is bundled."""
    return False


__all__ = ['BackendReview', 'ProductionBackendUnavailable', 'RemoteOps',
           'build_backend', 'live_backend_available']
