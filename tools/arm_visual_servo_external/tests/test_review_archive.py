import tempfile
from pathlib import Path
import unittest

from arm_visual_servo_external.remote.review_archive import (
    build_review_archive, verify_review_archive,
)


class ReviewArchiveTests(unittest.TestCase):
    def test_deterministic_offline_archive_and_hash_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            first=Path(directory)/'first.tar'
            second=Path(directory)/'second.tar'
            row1=build_review_archive(first)
            row2=build_review_archive(second)
            self.assertEqual(row1['sha256'],row2['sha256'])
            self.assertFalse(row1['deployment_allowed'])
            self.assertFalse(row1['robot_contacted'])
            verified=verify_review_archive(first)
            self.assertTrue(verified['valid'])
            self.assertFalse(verified['hardware_io_allowed'])
            self.assertGreater(verified['members'],2)
            with self.assertRaises(FileExistsError):
                build_review_archive(first)

    def test_corrupt_archive_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'candidate.tar'
            build_review_archive(path)
            raw=bytearray(path.read_bytes())
            needle=b'"schema":"aurora-static-owner-source-inventory-v1"'
            where=raw.find(needle)
            self.assertGreater(where,0)
            raw[where] ^= 1
            path.write_bytes(raw)
            with self.assertRaises(ValueError):
                verify_review_archive(path)


if __name__=='__main__':
    unittest.main(verbosity=2)
