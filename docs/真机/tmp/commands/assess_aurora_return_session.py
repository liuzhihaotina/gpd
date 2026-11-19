#!/usr/bin/env python3
"""Offline evaluation of captured static windows and independent home arrivals.

No network, ROS or motion. One capture directory is one arrival; frames are
within-arrival repeats, never counted as independent mechanical returns.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from analyze_aurora_return_images import compare

HOME=[500,600,825,110,500,300]


def load_bundle(directory,*,pulse_tolerance=2):
    directory=Path(directory);report=json.loads((directory/'report.json').read_text())
    if report.get('servo_command_sent') is not False or report.get('quality',{}).get('accepted') is not True:
        raise ValueError('capture not explicitly accepted read-only: '+str(directory))
    if report.get('expected_id6_to_id1')!=HOME:
        raise ValueError('not standard home/open capture')
    if len(report.get('frames',[]))!=10:
        raise ValueError('each bundle must contain exactly 10 frames')
    if (not isinstance(pulse_tolerance,int) or not 0<=pulse_tolerance<=2):
        raise ValueError('invalid feedback tolerance')
    settle=[report.get('settle_required_s',0),report.get('settle_feedback_observed_s',0)]
    if not np.isfinite(settle).all() or min(settle)<10:
        raise ValueError('capture lacks continuously monitored 10s settle evidence')
    for frame in report['frames']:
        for key in ('feedback_before','feedback_after'):
            obs=frame[key]
            if any(not np.isfinite(obs[str(i)]['pulse']) or
                   not np.isfinite(obs[str(i)]['receipt_age_s']) or
                   not 0<=obs[str(i)]['receipt_age_s']<1 or
                   abs(obs[str(i)]['pulse']-HOME[k])>pulse_tolerance
                   for k,i in enumerate((6,5,4,3,2,1))):
                raise ValueError('bundle frame feedback differs from home/open')
        if any(not np.isfinite(frame[key]) or not 0<=frame[key]<=limit
               for key,limit in [('rgb_cloud_gap_s',.03),('rgb_info_gap_s',.15)]):
            raise ValueError('unsynchronized RGB/cloud/CameraInfo')
        for key in ('image','cloud'):
            path=Path(frame[key])
            if path.is_absolute() or '..' in path.parts or not (directory/path).is_file():
                raise ValueError('missing/unsafe archived capture file')
        ci=frame['camera_info']
        K=np.asarray(ci['K'],float);D=np.asarray(ci['D'],float)
        if (ci['width']!=640 or ci['height']!=400 or ci['distortion_model']!='plumb_bob'
                or K.shape!=(9,) or D.shape!=(5,) or not np.isfinite(K).all()
                or not np.isfinite(D).all() or K[0]<=0 or K[4]<=0):
            raise ValueError('invalid Aurora camera intrinsics')
        if hashlib.sha256((directory/frame['image']).read_bytes()).hexdigest()!=frame['image_sha256']:
            raise ValueError('archived RGB hash mismatch')
    if report.get('camera_config_sha256') is None:
        raise ValueError('missing camera configuration hash')
    stamps=[tuple(f['rgb_header']['stamp']) for f in report['frames']]
    if len(set(stamps))!=len(stamps) or stamps!=sorted(stamps):
        raise ValueError('duplicate or unordered RGB timestamps')
    return report


def run_session(static_dirs,arrival_dirs,tracker,outdir,*,static_limit=.1,return_limit=.25):
    if (not np.isfinite([static_limit,return_limit]).all() or
            not 0<static_limit<return_limit):
        raise ValueError('invalid pixel screening limits')
    if len(static_dirs)<3:
        raise ValueError('need three independent static windows')
    directories=[Path(d).resolve() for d in [*static_dirs,*arrival_dirs]]
    if len(set(directories))!=len(directories):
        raise ValueError('capture directory reused as independent window/arrival')
    if outdir.exists():raise ValueError('refuse overwrite output directory')
    outdir.mkdir(parents=True)
    static=[load_bundle(d) for d in static_dirs]
    config_hashes={r['camera_config_sha256'] for r in static}
    if len(config_hashes)!=1:raise ValueError('camera config changed across static baseline')
    signatures=[]
    for report in static:
        for frame in report['frames']:
            ci=frame['camera_info']
            signatures.append(json.dumps({k:ci[k] for k in ('width','height','distortion_model','K','D')},sort_keys=True))
    if len(set(signatures))!=1:
        raise ValueError('camera intrinsics changed during baseline')
    intervals=[(r['frames'][0]['rgb_header']['stamp'],r['frames'][-1]['rgb_header']['stamp']) for r in static]
    if any(tuple(a[1])>=tuple(b[0]) for a,b in zip(intervals,intervals[1:])):
        raise ValueError('static windows overlap or are unordered')
    image_paths=[[Path(d)/f['image'] for f in r['frames']]
                 for d,r in zip(static_dirs,static)]
    anchor=image_paths[0][len(image_paths[0])//2]
    baseline_reports=[];baseline_values=[];baseline_sources=[]
    for wi,images in enumerate(image_paths):
        window=[]
        for j,img in enumerate(images):
            report=compare(tracker,anchor,img,outdir/f'static_w{wi}_f{j}.json')
            window.append(report)
            baseline_sources.append({'path':str(img),'sha256':hashlib.sha256(img.read_bytes()).hexdigest(),
                                     'window':wi,'frame':j})
        metrics=[r['accepted_tile_shift_median_px'] if r['measurement_available'] else None for r in window]
        baseline_values.extend(metrics);baseline_reports.extend(window)
    available=[x for x in baseline_values if x is not None]
    static_unavailable=(len(available)!=len(baseline_values))
    baseline_max=max(available) if available else None
    static_stable=(not static_unavailable and baseline_max<=static_limit)
    results=[];stop=None
    if static_unavailable:stop='static_baseline_measurement_unavailable'
    elif not static_stable:stop='static_baseline_unstable'
    for ai,directory in enumerate(arrival_dirs):
        if stop:break
        report=load_bundle(directory)
        if report['camera_config_sha256'] not in config_hashes:
            stop='camera_config_changed_during_return_series';break
        if any(json.dumps({k:f['camera_info'][k] for k in ('width','height','distortion_model','K','D')},sort_keys=True)!=signatures[0]
               for f in report['frames']):
            stop='camera_intrinsics_changed_during_return_series';break
        previous=static[-1] if not results else load_bundle(arrival_dirs[ai-1])
        if tuple(report['frames'][0]['rgb_header']['stamp'])<=tuple(previous['frames'][-1]['rgb_header']['stamp']):
            stop='return_capture_times_overlap_or_unordered';break
        images=[Path(directory)/f['image'] for f in report['frames']]
        event=[]
        for j,img in enumerate(images):
            result=compare(tracker,anchor,img,outdir/f'arrival_{ai}_f{j}.json')
            event.append(result)
        vals=[x['accepted_tile_shift_median_px'] if x['measurement_available'] else None for x in event]
        if any(x is None for x in vals):
            event_status='measurement_unavailable';stop=f'arrival_{ai}_measurement_unavailable'
        else:
            limit=max(return_limit,5*baseline_max)
            if max(vals)>limit:
                event_status='return_inconsistency_detected';stop=f'arrival_{ai}_return_inconsistency'
            else:
                event_status='no_large_shift_on_this_arrival_more_repeats_needed'
        results.append({'arrival_index':ai,'capture_directory':str(directory),
            'capture_bundle_count':1,'independent_arrival_count_verified':False,'frames_within_arrival':len(vals),
            'tile_shift_norm_px':vals,'max_shift_px':max([v for v in vals if v is not None],default=None),
            'status':event_status,'stop_before_next_arrival':stop is not None})
    complete=len(results)==len(arrival_dirs) and len(arrival_dirs)>=3 and stop is None
    output={'schema':'aurora-return-session-assessment-v1',
        'static_windows':len(static_dirs),'static_frames':sum(map(len,image_paths)),
        'static_frame_to_anchor_comparisons':len(baseline_values),
        'static_comparisons_are_independent_windows':False,
        'return_capture_bundles_compared':len(results),
        'return_frame_to_anchor_comparisons':sum(x['frames_within_arrival'] for x in results),
        'return_comparisons_are_independent_arrivals':False,
        'independent_arrival_motion_history_verified':False,
        'servo_state_semantics':'controller target cache, not measured hardware position',
        'hardware_arrival_or_physical_settle_verified':False,
        'frames_not_counted_as_arrivals':True,
        'camera_config_sha256':next(iter(config_hashes)),
        'static_baseline':{'measurement_available':not static_unavailable,'stable':static_stable,
            'pair_comparison_count':len(baseline_values),'max_anchor_shift_px':baseline_max,
            'limit_px':static_limit,'statuses':['static_baseline_stable' if static_stable else
                'static_baseline_unstable_or_unavailable']},
        'arrivals':results,'stop_reason':stop,
        'session_status':'no_large_shift_in_at_least_three_return_capture_bundles' if complete else
            'incomplete_or_stopped_before_three_return_bundles',
        'static_image_provenance':baseline_sources,
        'capture_report_provenance':[{'path':str(Path(d)/'report.json'),
            'sha256':hashlib.sha256((Path(d)/'report.json').read_bytes()).hexdigest()}
            for d in [*static_dirs,*arrival_dirs[:len(results)]]],
        'camera_hashes_per_arrival':[load_bundle(d)['camera_config_sha256'] for d in arrival_dirs[:len(results)]],
        'assessment_is_metric_accuracy':False,'mechanical_cause_identified':False,
        'execution_allowed':False,'servo_command_sent':False,
        'limitations':['servo feedback checks concern command cache and message arrival only',
            'image consistency only; no conversion to mm',
            'success at home does not validate other arm poses or grasp/TCP',
            'directory count does not prove independent mechanical arrivals; cross-check motion history',
            'texture/periodicity can make flow ambiguous',
            'scene stationarity is not proven solely by unchanged images']}
    (outdir/'assessment.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
    return output


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--tracker',type=Path,required=True)
    p.add_argument('--static',type=Path,nargs='+',required=True)
    p.add_argument('--arrival',type=Path,nargs='*',default=[])
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args()
    result=run_session(a.static,a.arrival,a.tracker,a.output_dir)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
