"""RemoteOps request-shape contract, NOT an executable production adapter.

No authenticated HostOps or long-lived process/ledger supervision exists.
Construction of RemoteOpsSSH and build_remote_ops is hard-denied, regardless
of injected transport, caller-created capability, or boolean provenance. The
fake SSH/socket rehearsal lives in tools/fake and never calls this builder.
"""
from dataclasses import dataclass

from arm_visual_servo_external.remote.openssh_transport import SSHTransportError

HELPER = '/tmp/aurora_static_owner_remote_helper.py'


@dataclass(frozen=True)
class RemoteHelperPolicy:
    helper_path: str = HELPER
    container: str = 'ArmPiUltra'
    user: str = 'ubuntu'
    shell: str = '/bin/zsh'
    control_scope: str = 'robot_host_pi'
    device_path: str = '/dev/rrc'
    ros_domain_id: str = '100'

    def validate(self):
        if self.helper_path != HELPER or self.container != 'ArmPiUltra':
            raise ValueError('fixed remote helper/container required')
        if self.user != 'ubuntu' or self.shell != '/bin/zsh' or self.control_scope != 'robot_host_pi':
            raise ValueError('fixed host control and container Owner scope required')
        if self.device_path != '/dev/rrc' or self.ros_domain_id != '100':
            raise ValueError('fixed production scope required')


class RemoteOpsSSH:
    """Disabled production boundary; no callable transport methods installed."""
    synthetic = False
    live_capability = False

    def __init__(self, *, transport, capability, policy=RemoteHelperPolicy()):
        raise SSHTransportError('HOLD: authenticated_live_host_ops_not_implemented')


def build_remote_ops(*, transport, capability, policy=RemoteHelperPolicy()):
    """No production HostOps provider exists; never return network adapter."""
    raise SSHTransportError('HOLD: authenticated_live_host_ops_not_implemented')


__all__=['HELPER','RemoteHelperPolicy','RemoteOpsSSH','build_remote_ops']
