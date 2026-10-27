"""Regression: the retired hand-eye OFFSET must never be applied implicitly."""
import importlib.util
import unittest
from pathlib import Path

import numpy as np

SCRIPT = Path('/ws/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py')
spec = importlib.util.spec_from_file_location('gpd_pose_to_arm', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class OffsetTests(unittest.TestCase):
    def test_default_zero_offset_preserves_position(self):
        pose = np.eye(4)
        pose[:3, 3] = [0.2, -0.1, 0.05]
        result = module.decompose_to_arm(pose)
        np.testing.assert_allclose(result['position'], pose[:3, 3], atol=1e-12)

    def test_explicit_tool_offset_is_applied(self):
        pose = np.eye(4)
        pose[:3, 3] = [0.2, -0.1, 0.05]
        result = module.decompose_to_arm(pose, tool_offset=(0.001, 0.002, 0.003))
        np.testing.assert_allclose(result['position'], [0.201, -0.098, 0.053], atol=1e-12)

    def test_retired_offset_literal_is_absent(self):
        text = SCRIPT.read_text()
        self.assertNotIn('OFFSET = np.array([+0.0100, +0.0090, -0.0690])', text)
        self.assertIn('retired', text.lower())


if __name__ == '__main__':
    unittest.main(verbosity=2)
