"""No-I/O authorization packet gate for one real static-read trial.

This module can say READY_FOR_EXPLICIT_AUTHORIZATION only when the proposed
scope is complete. It cannot inspect a robot, stop a process, open /dev/rrc,
connect SSH, authenticate an operator, or authorize execution by itself.
"""
from dataclasses import asdict, dataclass


READ_ORDER = (6, 5, 4, 3, 2, 1)


@dataclass(frozen=True)
class StaticAuthorizationPacket:
    authorization_id: str
    session_id: str
    boot_id_source: str
    target_source: str
    config_path: str
    target_env_name: str
    device_path: str = '/dev/rrc'
    mode: str = 'static_read_only'
    position_ids: tuple = READ_ORDER
    max_queries: int = 6
    retries: int = 0
    offset_reads: bool = False
    motion_writes: bool = False
    gripper_writes: bool = False
    stop_writes: bool = False
    publish_joint_states: bool = False
    auto_resume: bool = False
    auto_reverse: bool = False
    descent: bool = False
    close_gripper: bool = False
    operator_confirmation_required: bool = True
    real_execution: bool = False


def _nonempty(value):
    return isinstance(value, str) and bool(value.strip()) and not value.startswith('PENDING_')


def validate_packet(packet):
    reasons = []
    if not isinstance(packet, StaticAuthorizationPacket):
        return {'status': 'HOLD', 'ready_for_explicit_authorization': False,
                'execution_allowed': False, 'reasons': ['wrong_packet_type']}
    for field in ('authorization_id', 'session_id', 'boot_id_source',
                  'target_source', 'config_path', 'target_env_name', 'device_path'):
        if not _nonempty(getattr(packet, field)):
            reasons.append(field + '_missing')
    if packet.config_path != '/ws/docs/真机/tmp/commands/command_config.py':
        reasons.append('approved_config_path_required')
    if packet.target_env_name != 'ROBOT_SSH_TARGET':
        reasons.append('approved_target_env_name_required')
    if packet.target_source != 'command_config.py:ROBOT_SSH_TARGET':
        reasons.append('approved_target_source_required')
    if packet.device_path != '/dev/rrc':
        reasons.append('fixed_device_path_required')
    if packet.mode != 'static_read_only':
        reasons.append('static_read_only_required')
    if tuple(packet.position_ids) != READ_ORDER:
        reasons.append('fixed_id6_to_id1_order_required')
    if packet.max_queries != 6:
        reasons.append('six_query_budget_required')
    if packet.retries != 0:
        reasons.append('retry_forbidden')
    for field in ('offset_reads', 'motion_writes', 'gripper_writes', 'stop_writes',
                  'publish_joint_states', 'auto_resume', 'auto_reverse', 'descent',
                  'close_gripper'):
        if getattr(packet, field) is not False:
            reasons.append(field + '_must_be_false')
    if packet.operator_confirmation_required is not True:
        reasons.append('operator_confirmation_required')
    if packet.real_execution is not False:
        reasons.append('execution_must_remain_disabled_until_confirmation')
    return {
        'status': 'READY_FOR_EXPLICIT_AUTHORIZATION' if not reasons else 'HOLD',
        'ready_for_explicit_authorization': not reasons,
        'execution_allowed': False,
        'hardware_io_allowed': False,
        'motion_authorized': False,
        'reasons': sorted(set(reasons)),
        'scope': {
            'device_path': packet.device_path,
            'read_order': list(READ_ORDER),
            'max_queries': packet.max_queries,
            'mode': packet.mode,
            'no_motion': True,
            'no_gripper': True,
            'no_auto_resume': True,
        },
    }


def packet_dict(packet):
    if not isinstance(packet, StaticAuthorizationPacket):
        raise TypeError('StaticAuthorizationPacket required')
    return asdict(packet)


__all__ = ['READ_ORDER', 'StaticAuthorizationPacket', 'packet_dict',
           'validate_packet']
