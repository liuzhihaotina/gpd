import tempfile
from pathlib import Path
import unittest

from arm_visual_servo_external.remote.review_archive import build_review_archive
from arm_visual_servo_external.remote.review_audit import audit_review_archive


class ReviewAuditTests(unittest.TestCase):
    def test_archive_imports_closed_but_production_denied(self):
        with tempfile.TemporaryDirectory() as directory:
            archive=Path(directory)/'static-review.tar'
            build_review_archive(archive)
            result=audit_review_archive(archive)
        self.assertTrue(result['archive_valid'])
        self.assertTrue(result['import_closure_complete'])
        self.assertTrue(result['denial_markers_present'])
        self.assertTrue(result['go_for_offline_review'])
        self.assertFalse(result['go_for_deployment'])
        self.assertFalse(result['go_for_hardware_io'])
        self.assertFalse(result['go_for_motion'])
        self.assertEqual(result['missing_modules'],[])


if __name__=='__main__':unittest.main(verbosity=2)
