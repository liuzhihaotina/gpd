#!/usr/bin/env python3
"""Fresh depth-only sampling at verified home; no RGB or motion interfaces."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from audit_depth_tabletop_readonly import audit

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}
DEFAULT_OBSERVATION = {6: 500, 5: 620, 4: 825, 3: 110, 2: 500, 1: 300}


def summarize(reports):
    reasons = []
    if not reports or any(len(r['clusters']) != 1 for r in reports):
        reasons.append('expected one depth cluster per frame; identity ambiguous or missing')
        return {'measurement_stable': False, 'rejection_reasons': reasons}
    geometry = np.array([[*r['clusters'][0]['visible_surface_median_camera_m'],
                          *r['clusters'][0]['visible_tangent_spans_m'],
                          r['clusters'][0]['observed_height_percentiles_m'][3]] for r in reports])
    median = np.median(geometry, axis=0)
    mad = np.median(np.abs(geometry-median), axis=0)
    spread = np.ptp(geometry, axis=0)
    if np.max(mad) > .003 or np.max(spread) > .010:
        reasons.append('temporal geometry unstable')
    return {'measurement_stable': not reasons, 'rejection_reasons': reasons,
            'visible_surface_center_camera_m': median[:3].tolist(),
            'visible_tangent_spans_m': median[3:5].tolist(),
            'observed_top_height_m': float(median[5]),
            'mad_center_spans_height_m': mad.tolist(),
            'range_center_spans_height_m': spread.tolist(),
            'identity': 'single depth cluster; not independently verified object'}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--timeout', type=float, default=90)
    ap.add_argument('--expected-pulses', nargs=6, type=int, default=list(DEFAULT_OBSERVATION.values()), metavar=('ID6','ID5','ID4','ID3','ID2','ID1'))
    args = ap.parse_args()
    expected = dict(zip((6, 5, 4, 3, 2, 1), args.expected_pulses))
    if any(not 0 <= v <= 1000 for v in expected.values()):
        ap.error('expected pulses outside 0..1000')
    if not 5 <= args.frames <= 30 or not 0 < args.timeout <= 180:
        ap.error('frames 5..30, timeout 0..180 required')
    if args.output.exists() or args.output.with_suffix('.npz').exists():
        ap.error('refuse overwrite')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from servo_controller_msgs.msg import ServoStateList

    rclpy.init()
    node = rclpy.create_node('depth_only_tabletop_readonly')
    latest, states, state_times = {}, {}, {}
    reports, captures, errors, reasons = [], {}, [], []

    def cloud_callback(message):
        latest['cloud'], latest['arrival'] = message, time.monotonic()

    def state_callback(message):
        now = time.monotonic()
        for item in message.servo_state:
            sid, value = int(item.id), int(item.position)
            states[sid], state_times[sid] = value, now
            if sid in expected and abs(value-expected[sid]) > 8:
                reasons.append('arm/gripper left required observation state')

    node.create_subscription(PointCloud2, '/depth_cam/depth_registered/points', cloud_callback,
                             qos_profile_sensor_data)
    node.create_subscription(ServoStateList, '/controller_manager/servo_states', state_callback, 10)
    deadline, last_stamp = time.monotonic()+args.timeout, None
    try:
        while time.monotonic() < deadline and len(reports) < args.frames:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if reasons:
                break
            if 'cloud' not in latest or now-latest['arrival'] > 1:
                continue
            if not all(i in states and now-state_times[i] < 1 for i in HOME):
                continue
            cloud = latest['cloud']
            stamp = [cloud.header.stamp.sec, cloud.header.stamp.nanosec]
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            try:
                if cloud.header.frame_id != 'depth_camera_link':
                    raise ValueError('unexpected registered cloud frame')
                age = time.time()-(stamp[0]+stamp[1]*1e-9)
                if not 0 <= age <= 2:
                    raise ValueError('cloud timestamp not fresh in robot clock')
                points = np.asarray(point_cloud2.read_points_numpy(
                    cloud, field_names=('x', 'y', 'z'), skip_nans=True), dtype=float).reshape(-1, 3)
                report, groups = audit(points)
                report['cloud_stamp'] = stamp
                report['arm_id6_to_id1'] = [states[i] for i in (6, 5, 4, 3, 2, 1)]
                index = len(reports)
                captures['points_'+str(index)] = points.astype(np.float32)
                captures['stamp_'+str(index)] = np.array(stamp, dtype=np.int64)
                for ci, group in enumerate(groups):
                    captures[f'cluster_{index}_{ci}'] = group.astype(np.float32)
                reports.append(report)
                print('FRAME '+json.dumps({'index': index, 'clusters': report['clusters'],
                                          'cloud_stamp': stamp}, allow_nan=False), flush=True)
            except Exception as exc:
                errors.append(str(exc))
                print('ERROR '+str(exc), flush=True)
                if len(errors) >= 5:
                    reasons.append('five processing failures')
                    break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    quality = summarize(reports)
    reasons.extend(quality['rejection_reasons'])
    if len(reports) != args.frames:
        reasons.append('requested frame count not reached')
    quality.update(measurement_stable=not reasons, rejection_reasons=reasons,
                   absolute_accuracy_verified=False, grasp_ready=False)
    result = {'schema': 'depth-only-tabletop-samples-v1',
              'valid_frames': len(reports), 'frames_requested': args.frames,
              'rgb_subscribed': False, 'color_threshold_used': False,
              'user_size_prior_used': False, 'user_height_prior_used': False,
              'servo_command_sent': False, 'execution_allowed': False,
              'expected_id6_to_id1': [expected[i] for i in (6, 5, 4, 3, 2, 1)],
              'arm_feedback_id6_to_id1': [states.get(i) for i in (6, 5, 4, 3, 2, 1)],
              'quality': quality, 'errors': errors, 'frames': reports,
              'limitations': ['depth-only cluster is visible surface, not full object',
                              'no independently verified support/workspace/self-mask',
                              'no grasp target or contact-force control']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output.with_suffix('.npz'), **captures)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print('SUMMARY '+json.dumps({k: v for k, v in result.items() if k != 'frames'}, indent=2), flush=True)
    return 0 if not reasons else 2


if __name__ == '__main__':
    raise SystemExit(main())
