"""Human-directed read-only RGB capture + geometry, all tests offline."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

import numpy as np
from PIL import Image as PILImage

SCRIPT = Path(__file__).resolve().parents[1]/'src/human_direct/capture_red_block_rgb.py'
spec = importlib.util.spec_from_file_location('human_direct_red_block', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class RedBlockCaptureTests(unittest.TestCase):
    def test_rectangle_center_extrema_and_bbox_corners(self):
        rgb = np.full((80, 100, 3), 180, np.uint8)
        rgb[20:40, 30:50] = [210, 10, 10]
        row = module.locate_red(rgb, min_pixels=40)
        self.assertEqual(row['status'], 'DETECTED_PROXY_ONLY')
        self.assertEqual(row['center_xy_px'], [39.5, 29.5])
        self.assertEqual(row['bounding_box_xyxy_inclusive_px'], [30, 20, 49, 39])
        self.assertEqual(row['bounding_box_corners_xy_px'], {
            'top_left': [30,20], 'top_right': [49,20],
            'bottom_right': [49,39], 'bottom_left': [30,39]})
        self.assertNotIn('silhouette_boundary_points_xy_px', row)
        self.assertFalse(row['bounding_box_corners_are_physical_block_corners'])
        fit = row['fit_rectangle']
        self.assertEqual(len(fit['corners_xy_px']), 4)
        self.assertAlmostEqual(fit['size_wh_px'][0], 19.0, delta=0.6)
        self.assertAlmostEqual(fit['size_wh_px'][1], 19.0, delta=0.6)
        self.assertAlmostEqual(fit['center_xy_px'][0], 39.5, delta=0.6)
        self.assertAlmostEqual(fit['center_xy_px'][1], 29.5, delta=0.6)
        self.assertAlmostEqual(fit['area_px'], 361.0, delta=10.0)

    def test_min_area_rectangle_recovers_rotated_edges(self):
        import math
        theta = math.radians(30.0)
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        xs, ys = [], []
        for u, v in ((0, 0), (40, 0), (40, 20), (0, 20)):
            xs.append(cos_t*u - sin_t*v + 100)
            ys.append(sin_t*u + cos_t*v + 100)
        fit = module.fit_min_area_rectangle(np.asarray(xs), np.asarray(ys))
        self.assertAlmostEqual(fit['size_wh_px'][0], 40.0, delta=0.5)
        self.assertAlmostEqual(fit['size_wh_px'][1], 20.0, delta=0.5)
        self.assertAlmostEqual(fit['angle_deg'] % 90, 30.0, delta=0.5)
        self.assertAlmostEqual(fit['center_xy_px'][0], 100.0+20*cos_t-10*sin_t, delta=0.5)

    def test_missing_ambiguous_clipped_all_hold(self):
        rgb = np.full((60,90,3), 180, np.uint8)
        self.assertEqual(module.locate_red(rgb)['status'], 'HOLD')
        rgb[0:20,30:50] = [210, 0, 0]
        row=module.locate_red(rgb)
        self.assertIn('red_region_clipped_by_image_border',row['reasons'])
        rgb[35:55,60:80] = [210, 0, 0]
        row=module.locate_red(rgb)
        self.assertIn('multiple_large_red_regions',row['reasons'])

    def test_two_bottom_blobs_labeled_left_right_and_clipping(self):
        rgb=np.full((100,120,3),180,np.uint8)
        rgb[78:91,10:30]=20
        rgb[78:91,90:110]=20
        row=module.locate_gripper_tip_candidates(rgb,min_pixels=40)
        self.assertEqual(row['status'],'TWO_TIP_CANDIDATES_ONLY')
        self.assertTrue(row['pair_visible'])
        self.assertTrue(row['complete_visible'])
        self.assertEqual(row['left']['center_xy_px'],[19.5,84.0])
        self.assertEqual(row['right']['center_xy_px'],[99.5,84.0])
        self.assertEqual(row['left']['bounding_box_xyxy_inclusive_px'],[10,78,29,90])
        self.assertFalse(row['confirmed_gripper_fingertips'])
        self.assertFalse(row['contact_points_verified'])
        rgb[78:91,90:110]=180
        self.assertIn('fewer_than_two_bottom_dark_blobs',
                      module.locate_gripper_tip_candidates(rgb,min_pixels=40)['reasons'])
        rgb[78:100,95:120]=20
        clipped=module.locate_gripper_tip_candidates(rgb,min_pixels=40)
        self.assertEqual(clipped['status'],'TWO_TIP_CANDIDATES_CLIPPED')
        self.assertFalse(clipped['complete_visible'])
        self.assertTrue(clipped['right']['touches_image_border'])
        rgb[78:91,50:70]=20
        extra=module.locate_gripper_tip_candidates(rgb,min_pixels=40)
        self.assertEqual(extra['selection_method'],'expected_tip_anchors')
        self.assertEqual(extra['status'],'TWO_TIP_CANDIDATES_CLIPPED')
        self.assertEqual(len(extra['rejected_extra_bottom_components']),1)

    def test_anchor_pair_prefers_operator_x_over_shadow(self):
        rgb=np.full((400,640,3),180,np.uint8)
        rgb[370:400,30:110]=20      # shadow, far left
        rgb[374:400,177:245]=20     # left finger ~x=211
        rgb[353:400,525:637]=20     # right finger ~x=580
        row=module.locate_gripper_tip_candidates(rgb,min_pixels=80)
        self.assertEqual(row['selection_method'],'expected_tip_anchors')
        self.assertIsNotNone(row['left']); self.assertIsNotNone(row['right'])
        self.assertAlmostEqual(row['left']['center_xy_px'][0],211,delta=6)
        self.assertAlmostEqual(row['right']['center_xy_px'][0],581,delta=6)
        self.assertEqual(len(row['rejected_extra_bottom_components']),1)

    def test_ros_bgr8_with_row_padding_and_bad_length(self):
        data = bytes([5, 10, 220, 70, 80, 90, 0, 0, 3, 6, 200, 1, 2, 3, 0, 0])
        msg=SimpleNamespace(width=2,height=2,step=8,encoding='bgr8',data=data)
        rgb=module.decode_ros_rgb(msg)
        self.assertEqual(rgb.tolist(), [[[220,10,5],[90,80,70]],
                                          [[200,6,3],[3,2,1]]])
        msg.data=data[:-1]
        with self.assertRaisesRegex(ValueError,'length_mismatch'):
            module.decode_ros_rgb(msg)
        msg.data=data
        msg.encoding='mono8'
        with self.assertRaisesRegex(ValueError,'unsupported'):
            module.decode_ros_rgb(msg)

    def test_archived_image_replay_writes_images_and_results_no_ros(self):
        original=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png')
        with tempfile.TemporaryDirectory() as tmp:
            row=module.run(Path(tmp)/'case', input_image=original)
            self.assertEqual(row['provenance']['source'],'offline_input_image')
            self.assertFalse(row['provenance']['capture_clock_verified'])
            self.assertEqual(row['hardware_queries'],0)
            self.assertFalse(row['servo_command_sent'])
            self.assertFalse(row['grasp_center_verified'])
            self.assertEqual(row['detection']['status'],'DETECTED_PROXY_ONLY')
            self.assertNotIn('silhouette_boundary_points_xy_px',row['detection'])
            self.assertEqual(row['detection']['bounding_box_corners_xy_px'],{
                'top_left':[366,217],'top_right':[449,217],
                'bottom_right':[449,307],'bottom_left':[366,307]})
            tips=row['gripper_tip_candidates']
            self.assertEqual(tips['status'],'TWO_TIP_CANDIDATES_CLIPPED')
            self.assertTrue(tips['pair_visible'])
            self.assertFalse(tips['complete_visible'])
            self.assertLess(tips['left']['center_xy_px'][0],tips['right']['center_xy_px'][0])
            self.assertAlmostEqual(tips['left']['center_xy_px'][0],198.8384,places=3)
            self.assertAlmostEqual(tips['right']['center_xy_px'][0],589.0558,places=3)
            self.assertAlmostEqual(row['detection']['center_xy_px'][0],407.5943,places=3)
            self.assertAlmostEqual(row['detection']['center_xy_px'][1],262.4423,places=3)
            self.assertTrue((Path(tmp)/'case'/'raw_rgb.png').is_file())
            self.assertTrue((Path(tmp)/'case'/'annotated.png').is_file())
            self.assertTrue(row['axes_drawn_on_annotated_image'])
            self.assertEqual(row['pixel_axes']['x_end_xy_px'],[639,0])
            self.assertEqual(row['pixel_axes']['y_end_xy_px'],[0,399])
            self.assertEqual(row['pixel_axes']['width_height_px'],[640,400])
            self.assertEqual(row['pixel_axes']['x_major_tick_interval_px'],100)
            self.assertEqual(row['pixel_axes']['y_major_tick_interval_px'],100)
            raw=np.array(PILImage.open(Path(tmp)/'case'/'raw_rgb.png'))
            annotated=np.array(PILImage.open(Path(tmp)/'case'/'annotated.png'))
            self.assertFalse(np.array_equal(raw[0,40],annotated[0,40]))  # +x axis
            self.assertFalse(np.array_equal(raw[0,500],annotated[0,500]))  # full width
            self.assertFalse(np.array_equal(raw[300,0],annotated[300,0]))  # full height
            self.assertFalse(np.array_equal(raw[0,639],annotated[0,639]))  # x end
            self.assertFalse(np.array_equal(raw[399,0],annotated[399,0]))  # y end
            self.assertTrue(np.array_equal(raw[150,150],annotated[150,150]))  # scene untouched
            first=json.loads((Path(tmp)/'case'/'result.json').read_text())
            self.assertEqual(first['detection'],row['detection'])
            self.assertEqual(first['gripper_tip_candidates'],tips)
            # Same names are replaced; stale JSON must disappear.
            (Path(tmp)/'case'/'result.json').write_text('stale\n')
            second=module.run(Path(tmp)/'case', input_image=original)
            saved=json.loads((Path(tmp)/'case'/'result.json').read_text())
            self.assertEqual(saved['detection'],second['detection'])
            self.assertEqual(saved['gripper_tip_candidates'],second['gripper_tip_candidates'])
            self.assertEqual({p.name for p in (Path(tmp)/'case').iterdir()},
                             {'raw_rgb.png','annotated.png','result.json'})

    def test_default_data_location_and_refuse_symlink(self):
        self.assertEqual(module.DEFAULT_DATA, Path('/ws/tools/arm_visual_servo_external/data/tmp'))
        with tempfile.TemporaryDirectory() as tmp:
            target=Path(tmp)/'target';target.mkdir()
            link=Path(tmp)/'link';link.symlink_to(target, target_is_directory=True)
            with self.assertRaisesRegex(ValueError,'output_directory_must_not_be_symlink'):
                module.run(link, input_image=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png'))


    def test_refuse_symlink_output_without_changing_target(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'out';root.mkdir()
            victim=Path(tmp)/'victim';victim.write_bytes(b'preserve')
            (root/'result.json').symlink_to(victim)
            with self.assertRaisesRegex(ValueError,'output_file_symlink_refused'):
                module.run(root,input_image=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png'))
            self.assertEqual(victim.read_bytes(),b'preserve')
            self.assertFalse((root/'raw_rgb.png').exists())

    def test_header_stamp_must_be_recent_not_just_received_recently(self):
        from types import SimpleNamespace
        header=lambda sec,ns: SimpleNamespace(header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec,nanosec=ns)))
        self.assertAlmostEqual(module._header_age_s(header(100,0),100.5),.5)
        with self.assertRaisesRegex(ValueError,'stale_future'):
            module._header_age_s(header(100,0),103.)
        with self.assertRaisesRegex(ValueError,'stamp_invalid'):
            module._header_age_s(header(0,0),100.)

    def test_live_requires_explicit_production_domain_before_ros_import(self):
        from unittest.mock import patch
        with patch.dict('os.environ',{'ROS_DOMAIN_ID':'999'}):
            with self.assertRaisesRegex(RuntimeError,'ROS_DOMAIN_ID_100_required'):
                module.capture_one()


if __name__=='__main__': unittest.main(verbosity=2)
