"""Production SSH builder stays disabled even for caller-supplied fake proof."""
import unittest
from arm_visual_servo_external.remote.openssh_transport import (
    OpenSSHContainerTransport, SSHTransportError,
)
from arm_visual_servo_external.remote.production_remote_ops import (
    HELPER, RemoteHelperPolicy, RemoteOpsSSH, build_remote_ops,
)
from arm_visual_servo_external.remote.production_remote_adapter import LiveCapability


class StubTransport(OpenSSHContainerTransport):
    def __init__(self):self.calls=[]
    def request(self,*args,**kwargs):
        self.calls.append((args,kwargs))
        raise AssertionError('transport_must_never_run')


class ProductionRemoteOpsTests(unittest.TestCase):
    def test_constructor_and_builder_denied_before_any_request(self):
        transport=StubTransport()
        cap=LiveCapability('A','S','fake@invalid',enabled=True)
        for constructor in (RemoteOpsSSH,build_remote_ops):
            with self.subTest(constructor=constructor):
                with self.assertRaisesRegex(SSHTransportError,'authenticated_live_host_ops_not_implemented'):
                    constructor(transport=transport,capability=cap)
        self.assertEqual(transport.calls,[])
        self.assertFalse(RemoteOpsSSH.live_capability)

    def test_fixed_helper_and_policy_are_documentary_only(self):
        self.assertEqual(HELPER,'/tmp/aurora_static_owner_remote_helper.py')
        with self.assertRaises(ValueError):RemoteHelperPolicy(container='other').validate()


if __name__=='__main__':unittest.main(verbosity=2)
