"""No-I/O authorization contract for Aurora static-read trial.

Separates static position reads from first visual probe. Validation does not
launch, signal, open a serial device, contact ROS/SSH, or authorize motion.
"""
from dataclasses import dataclass, asdict


@dataclass(frozen=True)
class StaticReadTrialPlan:
    authorization_id: str
    boot_id: str
    original_owner_quiesce_required: bool
    global_fd_audit_required: bool
    mode: str
    position_ids: tuple = (6, 5, 4, 3, 2, 1)
    offset_reads_allowed: bool = False
    motion_writes_allowed: bool = False
    gripper_writes_allowed: bool = False
    retry_allowed: bool = False
    cache_fallback_allowed: bool = False
    auto_resume_old_owner: bool = False
    publish_joint_states: bool = False
    near_action_authorized: bool = False
    device_path: str = '/dev/rrc'


@dataclass(frozen=True)
class HighProbePlan:
    authorization_id: str
    source_static_session_id: str
    boot_id: str
    mode: str
    servo_id: int
    delta: int
    duration_s: float
    max_steps: int = 1
    descent_allowed: bool = False
    gripper_allowed: bool = False
    wrist_allowed: bool = False
    auto_reverse_allowed: bool = False
    requires_before_snapshot: bool = True
    requires_after_snapshot: bool = True
    requires_after_rgb: bool = True
    near_action_authorized: bool = False


def validate_static_plan(plan):
    reasons=[]
    if not isinstance(plan,StaticReadTrialPlan): return {'accepted':False,'reasons':['wrong_plan_type'],'hardware_io_allowed':False,'motion_authorized':False}
    if not plan.authorization_id.strip(): reasons.append('authorization_missing')
    if not plan.boot_id.strip(): reasons.append('boot_id_missing')
    if plan.mode!='static_read_only': reasons.append('static_mode_required')
    if tuple(plan.position_ids)!=(6,5,4,3,2,1): reasons.append('fixed_read_order_required')
    if plan.original_owner_quiesce_required is not True: reasons.append('original_quiesce_required')
    if plan.global_fd_audit_required is not True: reasons.append('global_fd_audit_required')
    if plan.offset_reads_allowed is not False: reasons.append('offset_reads_forbidden')
    if plan.motion_writes_allowed is not False: reasons.append('motion_writes_forbidden')
    if plan.gripper_writes_allowed is not False: reasons.append('gripper_writes_forbidden')
    if plan.retry_allowed is not False: reasons.append('retry_forbidden')
    if plan.cache_fallback_allowed is not False: reasons.append('cache_fallback_forbidden')
    if plan.auto_resume_old_owner is not False: reasons.append('auto_resume_forbidden')
    if plan.publish_joint_states is not False: reasons.append('joint_state_publish_forbidden')
    if plan.near_action_authorized is not False: reasons.append('near_action_separate_authorization_required')
    if plan.device_path!='/dev/rrc': reasons.append('unexpected_device_path')
    return {'accepted':not reasons,'reasons':sorted(set(reasons)),
            'hardware_io_allowed':False,'motion_authorized':False,
            'contract_valid':not reasons,
            'read_order':list(plan.position_ids),'mode':plan.mode,
            'auto_resume_allowed':False}


def validate_high_probe(plan):
    reasons=[]
    if not isinstance(plan,HighProbePlan): return {'accepted':False,'reasons':['wrong_plan_type'],'motion_authorized':False}
    if not plan.authorization_id.strip(): reasons.append('authorization_missing')
    if not plan.source_static_session_id.strip(): reasons.append('static_session_binding_missing')
    if not plan.boot_id.strip(): reasons.append('boot_id_missing')
    if plan.mode!='high_altitude_probe_only': reasons.append('high_probe_mode_required')
    if plan.servo_id not in (3,4,5,6): reasons.append('upstream_servo_only')
    if type(plan.delta) is not int or abs(plan.delta)!=1: reasons.append('exactly_one_pulse_required')
    if not (1<=plan.duration_s<=8): reasons.append('bounded_duration_required')
    if plan.max_steps!=1: reasons.append('single_step_required')
    if plan.descent_allowed is not False: reasons.append('descent_forbidden')
    if plan.gripper_allowed is not False: reasons.append('gripper_forbidden')
    if plan.wrist_allowed is not False: reasons.append('wrist_forbidden')
    if plan.auto_reverse_allowed is not False: reasons.append('blind_reverse_forbidden')
    if plan.requires_before_snapshot is not True: reasons.append('before_snapshot_required')
    if plan.requires_after_snapshot is not True: reasons.append('after_snapshot_required')
    if plan.requires_after_rgb is not True: reasons.append('after_rgb_required')
    if plan.near_action_authorized is not False: reasons.append('near_action_separate_authorization_required')
    return {'accepted':not reasons,'reasons':sorted(set(reasons)),
            'motion_authorized':False,'execution_allowed':False,
            'descent_allowed':False,'gripper_allowed':False,
            'servo_id':plan.servo_id,'delta':plan.delta}


def contract_dict(plan):
    if not isinstance(plan,(StaticReadTrialPlan,HighProbePlan)):
        raise TypeError('known trial plan required')
    return asdict(plan)
