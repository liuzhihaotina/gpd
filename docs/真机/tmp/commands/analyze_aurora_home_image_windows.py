#!/usr/bin/env python3
"""Session baseline/arrival audit with paper homography diagnostics.

Local images only; one motion arrival remains one event regardless of frame count.
A paper homography is image registration, never metric camera-motion calibration.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
from analyze_aurora_return_images import compare


def homography_summary(reference,repeat,tracker,out):
    proc=subprocess.run([str(tracker),str(reference),str(repeat),str(out)],
                        capture_output=True,text=True,timeout=30)
    if proc.returncode:raise RuntimeError(proc.stderr[-1000:])
    r=json.loads(out.read_text())
    return {'measurement_available':bool(r.get('measurement_available')),
        'paper_train_points':r.get('train_count'),'paper_holdout_points':r.get('holdout_count'),
        'paper_train_inliers':r.get('train_inliers'),
        'heldout_raw_displacement_median_px':r.get('holdout_raw_shift_median_px'),
        'heldout_registration_residual_median_px':r.get('holdout_residual_median_px'),
        'heldout_registration_residual_p95_px':r.get('holdout_residual_p95_px'),
        'heldout_residual_screen_passed':bool(r.get('measurement_available') and
            r.get('holdout_residual_median_px',float('inf'))<=.1 and
            r.get('holdout_residual_p95_px',float('inf'))<=.3),
        'residual_screen_is_physical_validation':False,
        'image_homography':r.get('homography_source_to_target'),
        'pixels_to_metric_camera_motion_inferred':False,
        'limitations':['homography maps image coordinates only',
                       'paper may move or deform; lighting/focus may change',
                       'no physical camera motion or arm backlash is thereby proven']}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline',type=Path,required=True)
    p.add_argument('--arrival',type=Path,required=True)
    p.add_argument('--later',type=Path,required=True)
    p.add_argument('--image-tracker',type=Path,required=True)
    p.add_argument('--paper-register',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('refuse overwrite')
    dirs=[a.baseline,a.arrival,a.later]
    reports=[json.loads((d/'report.json').read_text()) for d in dirs]
    if any(r.get('quality',{}).get('accepted') is not True for r in reports):
        raise SystemExit('capture rejected; do not compare as valid window')
    signatures=[]
    for r in reports:
        f=r['frames'][0];ci=f['camera_info']
        signatures.append((r['camera_config_sha256'],tuple(ci['K']),tuple(ci['D']),ci['width'],ci['height']))
    if len(set(signatures))!=1:raise SystemExit('camera config/intrinsics mismatch')
    images=[d/'rgb_05.png' for d in dirs]
    for img in images:
        if not img.is_file():raise SystemExit('missing paired image: '+str(img))
    outdir=a.output.parent/(a.output.stem+'_intermediate')
    outdir.mkdir(exist_ok=False)
    pairs=[]
    for i,j in ((0,1),(1,2),(0,2)):
        tile=compare(a.image_tracker,images[i],images[j],outdir/f'tiles_{i}_{j}.json')
        paper=homography_summary(images[i],images[j],a.paper_register,outdir/f'paper_{i}_{j}.json')
        pairs.append({'from':str(dirs[i]),'to':str(dirs[j]),
            'tile_measurement_available':bool(tile['measurement_available']),
            'accepted_tiles':tile['accepted_tiles'],'accepted_rows':tile['distinct_rows'],
            'accepted_columns':tile['distinct_columns'],
            'tiled_median_shift_norm_px':tile.get('accepted_tile_shift_median_px'),
            'paper_registration':paper})
    report={'schema':'aurora-home-image-window-audit-v1',
        'frame_selection':'fixed frame index 5 in each capture; not a multi-frame registration accuracy estimate',
        'pairs':pairs,
        'conclusion':'Reported quantities are image-plane transforms/residuals only. Spatial variation may indicate image rotation/perspective but does not identify physical cause.',
        'scene_stationarity_independently_verified':False,
        'camera_motion_in_millimeters_estimated':False,
        'mechanical_backlash_identified':False,'calibration_modified':False,
        'execution_allowed':False,'servo_command_sent':False,
        'source_reports':[{'path':str(d/'report.json'),'sha256':hashlib.sha256((d/'report.json').read_bytes()).hexdigest()} for d in dirs]}
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
