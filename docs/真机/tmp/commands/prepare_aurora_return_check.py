#!/usr/bin/env python3
"""Generate a review-only home-neighborhood return-check plan. Offline only.

No imports of ROS, SSH configuration, FK service or servo modules. Plan is
not executable; each proposed motion needs fresh FK/scene review and approval.
"""
import argparse
import json
from pathlib import Path

HOME=[500,600,825,110,500,300]


def build_plan():
    state=HOME.copy();steps=[]
    # Each cycle returns to the same home from opposite directions. Explicit
    # direction names replace ambiguous historical D/I trial names.
    for cycle in range(1,4):
        for offset in (-5,5):
            away=HOME.copy();away[0]+=offset
            for label,target in [('offset',away),('return',HOME.copy())]:
                number=len(steps)+1
                step={'step':number,'cycle':cycle,'kind':label,
                    'expected_start_id6_to_id1':state.copy(),
                    'proposed_target_id6_to_id1':target.copy(),
                    'publish_ids_if_later_authorized':[6],
                    'direction_id6':'increasing' if target[0]>state[0] else 'decreasing',
                    'duration_s':5,'capture_after':label=='return',
                    'fresh_fk_path_checked':False,'physical_clearance_checked':False,
                    'motion_authorized':False,'execution_allowed':False}
                if label=='return':
                    step['arrival_label']=f"cycle{cycle}_home_{step['direction_id6']}"
                    step['required_continuous_settle_feedback_s']=10
                    step['capture_frames']=10
                steps.append(step);state=target.copy()
    return {'schema':'aurora-home-return-check-review-v1',
        'status':'prepared_offline_robot_powered_off',
        'operator_last_report':'robot shut down; live state unknown',
        'robot_connection_attempted':False,'servo_command_sent':False,
        'execution_allowed':False,'home_id6_to_id1':HOME.copy(),
        'scope':'test image return consistency at home; no grasp or calibration deployment',
        'object_policy':'leave block and surrounding scene unchanged; marker not required',
        'before_any_motion':['user reports power restored',
            'read fresh six-axis feedback and FK; do not assume startup home',
            'verify Aurora camera config/intrinsics/streams',
            'collect three static home windows; retain raw RGB/cloud and camera info',
            'offline check distributed texture and static baseline before authorizing motion',
            'read-only FK review of full proposed ID6 interpolation plus field clearance review',
            'user confirms each concrete motion separately'],
        'capture_source_requirements':['latest continuously monitored ServoStateList; all six IDs',
            'feedback receipt freshness <=1s throughout 10s settle and every capture',
            'RGB/depth/CameraInfo arrival freshness <=1s',
            'RGB-cloud stamp gap <=30ms; RGB-Info gap <=150ms',
            'distinct increasing timestamps; preserve raw RGB/cloud/CameraInfo',
            'all windows use identical camera configuration SHA256 and intrinsics',
            'new output directory for every run; do not mix scene epochs'],
        'baseline_capture':{'expected_id6_to_id1':HOME.copy(),
            'pulse_tolerance':2,'feedback_max_age_s':1,
            'required_settle_feedback_s':10,'windows':3,'frames_per_window':10,
            'requested_minimum_window_gaps_s':[10,20],
            'use':'short-term image baseline only, not thermal stability certification'},
        'steps':steps,'independent_home_arrivals_planned':{'increasing':3,'decreasing':3},
        'arrival_count_is_not_frame_count':True,
        'image_screening':{'static_limit_px':.1,'return_limit_px':.25,
            'return_baseline_multiplier':5,'min_texture_tiles':3,
            'min_tile_columns':2,'min_tile_rows':2,
            'limits_are_diagnostic_not_metric_accuracy':True},
        'stop_conditions':['unexpected/stale feedback or camera configuration change',
            'operator sees interference, unexpected motion or scene moved',
            'insufficient distributed texture: measurement unavailable, never pass',
            'static image baseline exceeds 0.1px screen',
            'home-return image shift exceeds max(0.25px,5*static baseline)',
            'any motion publish status uncertain: query, never auto-resend'],
        'stop_behavior':'stop requesting further steps; preserve evidence; no auto-home or calibration write',
        'limitations':['home-neighborhood pass does not validate other arm configurations',
            'image changes cannot uniquely attribute mechanical cause',
            'unchanged pixels do not prove TCP or metric accuracy',
            'periodic paper grids may need independent texture verification',
            'paths are proposals, not FK/physical clearance verification']}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    result=build_plan()
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print('Prepared offline:',a.output,'12 unapproved motion proposals; no robot access')


if __name__=='__main__':
    main()
