"""Readiness/after-action observer only; cannot arm owner or publish commands.

Fail-closed missing-source/time/identity checks. This is not an OS/process
watchdog, collision monitor or emergency stop, and does not establish clearance.
"""
import math
from arm_visual_servo_external.vision.visual_gate import ImageStepGate


class ReadinessSupervisor:
    def __init__(self, *, clock, boot_id, reference_id, max_state_age=.8):
        if (not boot_id or not reference_id or not math.isfinite(max_state_age)
                or not 0 < max_state_age <= .8):
            raise ValueError('explicit identity and bounded state age required')
        self.clock, self.boot_id, self.reference_id = clock, boot_id, reference_id
        self.max_state_age = max_state_age
        self._last_source_stamp = None
        self.fault = None
        self._last_frame = None
        self.visual = ImageStepGate(clock=clock)

    def check(self, *, snapshot, observation, features, boot_id,
              motion_sent_monotonic=None, previous=None):
        reasons = []
        if self.fault: reasons.append(self.fault)
        now = self.clock()
        if boot_id != self.boot_id: reasons.append('boot_changed')
        if snapshot is None:
            reasons.append('missing_hardware_state')
        else:
            ids = [s.servo_id for s in snapshot.samples]
            if sorted(ids) != list(range(1, 7)): reasons.append('missing_or_duplicate_axes')
            if (not math.isfinite(snapshot.started_monotonic)
                    or not math.isfinite(snapshot.finished_monotonic)
                    or not 0 <= snapshot.finished_monotonic-snapshot.started_monotonic <= .8
                    or snapshot.finished_monotonic > now): reasons.append('state_window_invalid')
            for sample in snapshot.samples:
                if (sample.source != 'matching_hardware_reply' or type(sample.value) is not int
                        or not 0 <= sample.value <= 1000): reasons.append('not_hardware_measurement')
                if (not math.isfinite(sample.sent_monotonic) or not math.isfinite(sample.received_monotonic)
                        or not snapshot.started_monotonic <= sample.sent_monotonic < sample.received_monotonic <= snapshot.finished_monotonic
                        or not 0 <= now-sample.received_monotonic <= self.max_state_age): reasons.append('state_stale_or_invalid_time')
        if observation is None:
            reasons.append('missing_valid_grasp_observation')
        else:
            if observation.reference_id != self.reference_id: reasons.append('reference_changed')
            try: self.visual._valid(observation)
            except (ValueError, RuntimeError): reasons.append('visual_gate_hold')
        if features is None or features.source != 'live_monotonic':
            reasons.append('missing_live_image')
        else:
            if features.frame_id == self._last_frame: reasons.append('duplicate_image')
            if (self._last_source_stamp is not None and features.captured_monotonic is not None
                    and features.captured_monotonic <= self._last_source_stamp):
                reasons.append('nonadvancing_image_timestamp')
            if (observation is not None and features.captured_monotonic != observation.stamp):
                reasons.append('image_observation_binding_mismatch')
            if (features.captured_monotonic is None or features.received_monotonic is None
                    or not 0 <= now-features.captured_monotonic <= .5
                    or not features.captured_monotonic <= features.received_monotonic <= now
                    or not features.object_visible): reasons.append('image_stale_or_invalid')
        if motion_sent_monotonic is not None:
            if (not math.isfinite(motion_sent_monotonic) or motion_sent_monotonic > now
                    or observation is None or observation.stamp <= motion_sent_monotonic):
                reasons.append('no_post_motion_image')
            if previous is None: reasons.append('missing_before_observation')
            if (snapshot is None or not math.isfinite(motion_sent_monotonic)
                    or any(s.sent_monotonic <= motion_sent_monotonic for s in snapshot.samples)):
                reasons.append('no_post_motion_hardware_measurement')
        if reasons:
            self.fault = self.fault or ';'.join(sorted(set(reasons)))
            return {'status':'HOLD', 'reasons':sorted(set(reasons)), 'can_propose':False,
                    'execution_allowed':False, 'grasp_ready':False, 'automatic_return_allowed':False}
        self._last_frame = features.frame_id
        self._last_source_stamp = features.captured_monotonic
        if motion_sent_monotonic is not None:
            try: assessment = self.visual.assess(previous, observation, sent_monotonic=motion_sent_monotonic)
            except (ValueError, RuntimeError):
                assessment = {'improved':False, 'hold_reason':self.visual.hold_reason}
            if not assessment['improved']:
                self.fault = assessment['hold_reason'] or 'visual_assessment_failed'
                return {'status':'HOLD', 'reasons':[self.fault], 'can_propose':False,
                        'execution_allowed':False, 'grasp_ready':False, 'automatic_return_allowed':False}
        return {'status':'READY_FOR_PROPOSAL_ONLY', 'reasons':[], 'can_propose':True,
                'execution_allowed':False, 'grasp_ready':False, 'automatic_return_allowed':False}
