#!/usr/bin/env python3
"""Audit final manual XY records and historical grasp evidence, offline only.

Fits descriptive TCP+grid-origin model with honest leave-one-pose-out replay.
Never treats FK as hardware measurement or relabels a historical grasp truth.
"""
import hashlib
import json
import re
from pathlib import Path
import numpy as np
from audit_aurora_hardware_fk_sensitivity import archived_matrix

ROOT=Path('/ws/docs/真机/tmp')
SOURCE=ROOT/'docs/手动调节位姿.md'


def source(path):return {'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}


def load_manual():
    text=SOURCE.read_text();rows=[]
    for i in range(1,7):
        block=text.split(f'## 位姿{i}\n',1)[1].split('\n## ',1)[0]
        tips=[]
        for side in ('左','右'):
            match=re.search(side+r'夹爪 ->向前：(\d+(?:\.\d+)?)mm，向(左|右)：(\d+(?:\.\d+)?)mm',block)
            if match is None:raise ValueError('missing tip coordinates')
            tips.append([float(match[1]),float(match[3])*(1 if match[2]=='左' else -1)])
        pos=[float(x) for x in re.search(r'FK position=\[([^]]+)\]',block)[1].split(',')]
        quaternion=[float(x) for x in re.findall(r'[wxyz]=(-?\d+(?:\.\d+)?)',block)]
        if len(quaternion)!=4:raise ValueError('bad quaternion')
        T=archived_matrix(pos+quaternion);m=np.mean(tips,axis=0)/1000
        # Pxy + Rxy Ttcp = Fxy + measured-relative-xy.
        A=np.column_stack([T[:2,:3],-np.eye(2)])
        b=m-T[:2,3]
        rows.append({'id':i,'tips_mm':tips,'center_mm':(m*1000).tolist(),
            'tip_separation_mm':float(np.linalg.norm(np.subtract(*tips))),
            'A':A,'b':b})
    return rows


def fit(rows):
    A=np.vstack([r['A'] for r in rows]);b=np.concatenate([r['b'] for r in rows])
    x,_,rank,s=np.linalg.lstsq(A,b,rcond=None)
    return x,{'rank':int(rank),'columns':5,'singular_values':s.tolist(),
        'condition_number':float(s[0]/s[-1]),'tcp_m':x[:3].tolist(),'grid_fixed_point_base_xy_m':x[3:].tolist()}


def summary(rows):
    x,info=fit(rows);errors=[];loo=[]
    for row in rows:
        delta=(row['A']@x-row['b'])*1000
        errors.append({'pose':row['id'],'xy_residual_mm':delta.tolist(),'norm_mm':float(np.linalg.norm(delta))})
        train=[r for r in rows if r['id']!=row['id']];xx,diag=fit(train)
        d=(row['A']@xx-row['b'])*1000
        loo.append({'pose':row['id'],'xy_prediction_error_mm':d.tolist(),
            'norm_mm':float(np.linalg.norm(d)),'training_rank':diag['rank'],
            'training_condition_number':diag['condition_number']})
    norms=np.array([r['norm_mm'] for r in errors]);ln=np.array([r['norm_mm'] for r in loo])
    return {'pose_ids':[r['id'] for r in rows],**info,'in_sample':errors,
        'in_sample_rms_radial_mm':float(np.sqrt(np.mean(norms**2))),
        'in_sample_max_radial_mm':float(max(norms)),'leave_one_pose_out':loo,
        'loo_rms_radial_mm':float(np.sqrt(np.mean(ln**2))),
        'loo_max_radial_mm':float(max(ln)),
        'not_independent_robot_accuracy_or_current_performance':True}


def main():
    rows=load_manual();groups={'all_six_final_document_values':rows,
        'historical_primary_subset_1_2_3_4_6':[r for r in rows if r['id']!=5]}
    correction=ROOT/'data/perception_plane_correction_v1.json';c=json.loads(correction.read_text())
    primary=[r for r in rows if r['id']!=5];primary_x,_=fit(primary)
    excluded=next(r for r in rows if r['id']==5)
    excluded_delta=(excluded['A']@primary_x-excluded['b'])*1000
    later_path=ROOT/'data/aurora_static_Y140L40_v1/base_chain_audited.json'
    later=json.loads(later_path.read_text());fixed=np.asarray(c['scope']['fixed_point_base_xy_m'])
    later_grid=(np.asarray(later['center_base_corrected_m'])[:2]-fixed)*1000
    later_gap=later_grid-np.array([140.,40.])
    fresh=ROOT/'data/aurora_static_center_sensitivity_v1.json'
    report={'schema':'historical-manual-grid-capability-audit-v1','sources':[source(p) for p in (SOURCE,correction,fresh,later_path)],
        'manual_tip_records':[{k:v for k,v in r.items() if k not in ('A','b')} for r in rows],
        'fits':{k:summary(v) for k,v in groups.items()},
        'independent_xy_point_historical':{'target_grid_mm':[160,-70],
            'measured_left_tip_mm':[167,-40],'measured_right_tip_mm':[157,-103],
            'measured_midpoint_mm':[162,-71.5],'radial_error_mm':2.5,
            'scope':'one separate physically measured pointing pose, not repeated grasp accuracy',
            'source':str(ROOT/'plan/手动网格纸五姿态_TCP拟合规划.md')},
        'aurora_old_perception_model':{'training_count':len(c['training']),
            'training_rms_mm':c['training_stats']['rms_mm'],
            'training_max_mm':c['training_stats']['max_mm'],
            'holdout_count':len(c['validation']),
            'holdout_radial_mm':c['validation_stats']['max_mm'],
            'scope':'home/old estimator/red28mm block/old grid labels, not end-to-end grasp',
            'independent_absolute_base_origin':False},
        'historically_excluded_pose5':{'exclusion_preexisting_not_new_model_selection':True,
            'prediction_error_mm':excluded_delta.tolist(),'error_norm_mm':float(np.linalg.norm(excluded_delta)),
            'outlier_cause_resolved':False,'must_not_be_hidden_by_subset_statistics':True},
        'final_manual_values_differ_from_old_summary':{'pose1_midpoint_mm':[149.5,-22.],
            'old_summary_pose1_midpoint_mm':[147.,-22.5],
            'pose5_midpoint_mm':[183.5,-39.],
            'old_summary_pose5_midpoint_mm':[183.5,-38.],
            'policy':'current raw document used; historical report unchanged'},
        'later_aurora_old_model_coarse_check':{'source':str(later_path),
            'operator_grid_center_mm':[140.,40.],
            'legacy_estimator_predicted_grid_mm':later_grid.tolist(),
            'difference_mm':later_gap.tolist(),'difference_norm_mm':float(np.linalg.norm(later_gap)),
            'operator_labels_are_coarse_not_metrology':True,
            'old_holdout_is_not_cross_session_accuracy_guarantee':True},
        'grasp_evidence':[
            {'name':'A','grid_mm':[160,-70],'outcome':'grasp_and_lift_success',
             'limitation':'setup includes height/contact calibration; one XY physical pointing check'},
            {'name':'B','grid_mm':[97,38],'outcome':'supervised_grasp_and_lift_success',
             'limitation':'wrist and lateral alignment manually adjusted; model anchor, not blind holdout'},
            {'name':'C_historical','recorded_grid_mm':[130,-20],'outcome':'grasp_success_without_manual_XY_adjustment',
             'limitation':'later position/direction label corrected; not valid labeled perception holdout'},
            {'name':'C2_corrected','grid_mm':[130,20],'outcome':'perception_holdout_only',
             'limitation':'not a repeat of old C grasp; height split gate rejected proposed standard motion'},
            {'name':'D','grid_mm':[120,80],'outcome':'grasp_and_lift_success_without_manual_XY_adjustment',
             'limitation':'height/closure/lift modified by operator; later perception training point'},
            {'name':'E','grid_mm':[175,-120],'outcome':'grasp_and_lift_success_without_manual_XY_adjustment',
             'limitation':'pitch45 and final descent selected during supervised session; later height/model anchor'}],
        'accuracy_claims':{'proven_general_xy_bound_mm':None,'proven_general_z_bound_mm':None,
            'proven_general_angle_bound_deg':None,'proven_repeat_success_probability':None,
            'physical_accuracy_ceiling_identified':False,
            'evidence_supported_local_working_goal_mm':[3,5],
            'working_goal_is_guarantee':False,
            'basis':'historical single2.5mm physical XY point and local successful known-object grasps, not full-workspace/reboot validation'},
        'route':'reuse local fixed-table/reference-orientation known-object empirical pipeline; do not require full3D calibration before useful local picking; no deployment or movement',
        'robot_contacted':False,'parameters_written':False,'execution_allowed':False}
    p=ROOT/'data/historical_manual_grid_capability_audit_20261022_v2.json'
    if p.exists():raise ValueError('refuse overwrite')
    p.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    for k,v in report['fits'].items():print(k,'fitRMS',v['in_sample_rms_radial_mm'],'fitMax',v['in_sample_max_radial_mm'],'LOORMS',v['loo_rms_radial_mm'],'LOOMax',v['loo_max_radial_mm'],'condition',v['condition_number'])
    print('FINAL_CENTERS',[(r['id'],r['center_mm']) for r in rows]);print('REPORT',p)


if __name__=='__main__':main()
