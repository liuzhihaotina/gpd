"""Host preflight CLI uses temporary regular files only."""
import json
import os
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.tools.audit.host_preflight_offline import (
    inspect_fake_file, main, write_report,
)


class HostPreflightOfflineTests(unittest.TestCase):
    def test_fake_file_owner_holds_without_serial_permission(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bus = root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            fd = os.open(bus, os.O_RDONLY)
            try:
                result = inspect_fake_file(bus)
            finally:
                os.close(fd)
        self.assertEqual(result['status'], 'HOLD')
        self.assertTrue(result['fake_path'].endswith('fake-bus.regular-file'))
        self.assertFalse(result['static_read_allowed'])
        self.assertFalse(result['quiesce_allowed'])
        self.assertFalse(result['serial_open_allowed'])
        self.assertFalse(result['ssh_connected'])
        self.assertFalse(result['robot_contacted'])

    def test_report_is_one_shot_and_synthetic(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bus = root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            report = inspect_fake_file(bus)
            path = write_report(report, root/'out')
            row = json.loads(path.read_text())
            self.assertEqual(row['status'], 'HOLD')
            self.assertTrue(row['evidence']['synthetic'])
            with self.assertRaises(FileExistsError):
                write_report(report, root/'out')

    def test_real_device_and_alias_are_rejected_before_observation(self):
        with self.assertRaises(ValueError):
            inspect_fake_file('/dev/rrc')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bus = root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            alias = root/'alias'
            alias.symlink_to(bus)
            with self.assertRaises(ValueError):
                inspect_fake_file(alias)

    def test_cli_requires_explicit_fake_file_and_output(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bus = root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            self.assertEqual(main(['--fake-regular-file',str(bus),
                                   '--output-dir',str(root/'out')]),0)
            row=json.loads((root/'out'/'report.json').read_text())
            self.assertEqual(row['status'],'HOLD')
            self.assertFalse(row['serial_open_allowed'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
