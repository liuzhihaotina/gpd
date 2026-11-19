#!/usr/bin/env python3
"""Offline tiled-image repeatability assessment; no robot interface.

Pixel screening is not metric accuracy, physical causation or motion approval.
Only same-view endpoint images belong in a return comparison.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np


def pair_metric(report):
    if report.get('schema')!='aurora-return-tiled-flow-v1':
        raise ValueError('unexpected tracker schema')
    if not report.get('measurement_available'):
        return None
    value=float(report['accepted_tile_shift_median_px'])
    if not np.isfinite(value) or value<0:
        raise ValueError('invalid image shift')
    return value


def assess(static_reports,return_reports,*,stable_limit_px=.1,return_limit_px=.25):
    if (not np.isfinite([stable_limit_px,return_limit_px]).all()
            or stable_limit_px<=0 or return_limit_px<=stable_limit_px):
        raise ValueError('invalid pixel screening limits')
    s=[pair_metric(r) for r in static_reports];r=[pair_metric(x) for x in return_reports]
    reasons=[]
    if len(s)<5 or not r:reasons.append('insufficient_comparison_pairs')
    if any(x is None for x in s+r):reasons.append('insufficient_spatially_distributed_texture')
    if reasons:state='measurement_unavailable'
    else:
        baseline=max(s)
        if baseline>stable_limit_px:
            state='static_baseline_unstable';reasons.append('static_flow_exceeds_screening_limit')
        elif max(r)>max(return_limit_px,5*baseline):
            # An anomaly in the first arrival is enough to stop collection;
            # do not require three more robot moves to declare it.
            state='return_inconsistency_detected';reasons.append('return_flow_exceeds_baseline_and_absolute_screening')
        elif len(r)<3:
            state='measurement_unavailable';reasons.append('insufficient_comparison_pairs')
        else:state='no_large_image_shift_detected'
    return {'schema':'aurora-return-image-assessment-v1','status':state,
        'static_pair_count':len(s),'return_pair_count':len(r),
        'static_shift_px':s,'return_shift_px':r,'reasons':reasons,
        'screening_limits':{'static_limit_px':stable_limit_px,
            'return_limit_px':return_limit_px,'baseline_multiplier':5},
        'pixel_limits_are_metric_accuracy':False,'physical_backlash_identified':False,
        'scene_motion_independently_excluded':False,
        'execution_allowed':False,'servo_command_sent':False,
        'limitations':['same-view image consistency, not full mechanical pose repeatability',
            'multiple tiles can miss motion in poorly textured regions',
            'periodic patterns can still produce ambiguous correspondences',
            'no-large-shift result does not validate hand-eye, TCP or grasp accuracy']}


def compare(tracker,reference,repeat,output):
    proc=subprocess.run([str(tracker),str(reference),str(repeat),str(output)],
                        capture_output=True,text=True,timeout=20)
    if proc.returncode:raise RuntimeError(proc.stderr[-1000:])
    return json.loads(output.read_text())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--tracker',type=Path,required=True)
    p.add_argument('--reference',type=Path,required=True)
    p.add_argument('--static',type=Path,nargs='+',required=True)
    p.add_argument('--return-images',type=Path,nargs='+',required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=False)
    reports={}
    for label,images in [('static',a.static),('return',a.return_images)]:
        reports[label]=[compare(a.tracker,a.reference,image,a.output_dir/f'{label}_{i:03d}.json')
                        for i,image in enumerate(images)]
    result=assess(reports['static'],reports['return'])
    result['reference_sha256']=hashlib.sha256(a.reference.read_bytes()).hexdigest()
    result['sources']=[{'path':str(x),'sha256':hashlib.sha256(x.read_bytes()).hexdigest()}
                       for x in [a.reference,*a.static,*a.return_images]]
    result['independent_robot_arrivals']='unknown; must be supplied by capture history, never image count'
    (a.output_dir/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
