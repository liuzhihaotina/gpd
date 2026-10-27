import unittest
from arm_visual_servo_external.remote.production_remote_adapter import FakeRemoteOps, LiveCapability
from arm_visual_servo_external.remote.production_remote_backend import (BackendReview,
                                        ProductionBackendUnavailable,
                                        build_backend,live_backend_available)

class BackendWiringTests(unittest.TestCase):
    def capability(self): return LiveCapability('AUTH','SESSION','pi@example',enabled=True)
    def review(self, **changes):
        d=dict(reviewer_id='reviewer',review_id='review-1',source_hash='a'*64,approved=True)
        d.update(changes);return BackendReview(**d)
    def test_no_provider_means_unavailable(self): self.assertFalse(live_backend_available())
    def test_review_required_before_build(self):
        with self.assertRaises(ProductionBackendUnavailable): build_backend(ops=FakeRemoteOps(),capability=self.capability(),review=self.review(approved=False))
    def test_review_hash_and_identity_required(self):
        for changes in ({'reviewer_id':''},{'review_id':''},{'source_hash':'x'},{'approved':False}):
            with self.assertRaises(ProductionBackendUnavailable): build_backend(ops=FakeRemoteOps(),capability=self.capability(),review=self.review(**changes))
    def test_claimed_live_provider_still_cannot_build_production_backend(self):
        class ClaimedLive(FakeRemoteOps):
            synthetic=False
            live_capability=True
        with self.assertRaisesRegex(ProductionBackendUnavailable,'authenticated_live_backend_not_implemented'):
            build_backend(ops=ClaimedLive(),capability=self.capability(),
                          review=self.review())

    def test_fake_ops_cannot_build_live_adapter(self):
        with self.assertRaises(ProductionBackendUnavailable):
            build_backend(ops=FakeRemoteOps(),capability=self.capability(),
                          review=self.review())

if __name__=='__main__':unittest.main(verbosity=2)
