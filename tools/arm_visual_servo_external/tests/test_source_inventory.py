import tempfile
from pathlib import Path
import unittest

from arm_visual_servo_external.remote.source_inventory import (
    SOURCE_FILES, build_manifest,
)


class SourceInventoryTests(unittest.TestCase):
    def test_pinned_source_inventory_is_offline_only(self):
        result = build_manifest()
        self.assertEqual(len(result['source_files']),len(SOURCE_FILES))
        self.assertEqual(len({row['relative_path'] for row in result['source_files']}),
                         len(SOURCE_FILES))
        self.assertTrue(all(len(row['sha256']) == 64 for row in result['source_files']))
        self.assertFalse(result['fake_tools_included'])
        self.assertFalse(result['credentials_included'])
        self.assertFalse(result['ssh_connected'])
        self.assertFalse(result['device_opened'])
        self.assertFalse(result['deployment_allowed'])
        self.assertFalse(result['hardware_io_allowed'])
        self.assertFalse(result['motion_authorized'])
        self.assertFalse(any('/tools/' in row['relative_path'] for row in result['source_files']))

    def test_mismatched_sdk_hash_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            fake_sdk=Path(directory)/'sdk.py'
            fake_sdk.write_text('NOT THE ARCHIVED SDK\n')
            with self.assertRaisesRegex(ValueError,'archived_sdk_hash_mismatch'):
                build_manifest(sdk=fake_sdk)


if __name__ == '__main__':
    unittest.main(verbosity=2)
