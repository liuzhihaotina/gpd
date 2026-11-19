#!/usr/bin/env python3
"""Compare within-capture static image motion with prior return-pose motion.

Offline only. Short static sequences cannot bound long-term thermal drift.
No ROS/SSH or servo interface. Do not infer mechanical cause from these images.
"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np

REGIONS = ('marker_and_border', 'white_weight', 'purple_weight', 'right_box')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--reference', required=True, type=Path)
    ap.add_argument('--repeat', required=True, type=Path)
    ap.add_argument('--cross-summary', required=True, type=Path)
    ap.add_argument('--tracker', required=True, type=Path)
    ap.add_argument('--output-dir', required=True, type=Path)
    args = ap.parse_args()
    if args.output_dir.exists():
        ap.error('refuse overwrite')
    args.output_dir.mkdir(parents=True)
    cross = json.loads(args.cross_summary.read_text())
    result = {'schema': 'aurora-static-vs-return-motion-v1', 'captures': {},
              'user_scene_stationary_confirmed': True,
              'scene_stationary_source': 'user reports paper and all weights unchanged throughout',
              'servo_command_sent': False, 'execution_allowed': False,
              'limitations': ['two short static captures, one mechanical return trial',
                              'does not exclude long-term temperature/focus/illumination drift',
                              'pixels are not independent metric TCP observations',
                              'no attribution to backlash vs mount flex vs other camera effects']}
    for label, directory in (('reference', args.reference), ('repeat', args.repeat)):
        capture = json.loads((directory/'report.json').read_text())
        frames = capture['frames']
        if not capture['quality']['accepted'] or len(frames) != 10:
            raise ValueError('expected accepted 10-frame capture')
        collected = {k: [] for k in REGIONS}
        for index in range(1, len(frames)):
            out = args.output_dir/f'{label}_static_{index:02d}.json'
            subprocess.run([str(args.tracker), str(directory/frames[0]['image']),
                            str(directory/frames[index]['image']), str(out)],
                           capture_output=True, check=True, timeout=20)
            r = json.loads(out.read_text())
            for region in r['regions']:
                if region['name'] in REGIONS and region['accepted_features'] >= 12:
                    collected[region['name']].append([region['median_dx_px'], region['median_dy_px']])
        def stamp(f):
            sec, ns = f['rgb_header']['stamp']
            return sec+ns*1e-9
        entry = {'source': str(directory.resolve()), 'duration_s': stamp(frames[-1])-stamp(frames[0]),
                 'capture_report_sha256': hashlib.sha256((directory/'report.json').read_bytes()).hexdigest(),
                 'regions': {}}
        for region, values in collected.items():
            if len(values) != 9:
                raise ValueError(f'{label}/{region}: insufficient valid tracking')
            v = np.array(values)
            reference_shift = cross['regions'][region]
            shift = np.array([reference_shift['median_dx_px'], reference_shift['median_dy_px']])
            static_max = float(np.linalg.norm(v, axis=1).max())
            entry['regions'][region] = {'tracked_pairs': len(v),
                                        'static_shift_norm_median_px': float(np.median(np.linalg.norm(v, axis=1))),
                                        'static_shift_norm_max_px': static_max,
                                        'return_capture_shift_norm_px': float(np.linalg.norm(shift)),
                                        'return_shift_to_static_max_ratio': float(np.linalg.norm(shift)/max(static_max, 1e-9))}
        result['captures'][label] = entry
    (args.output_dir/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
