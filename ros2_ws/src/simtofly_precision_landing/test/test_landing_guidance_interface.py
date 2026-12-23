import unittest
from simtofly_precision_landing.target_tracker import TargetTracker, TargetTrackStatus
from simtofly_precision_landing.landing_guidance_interface import evaluate_guidance, status_to_code
class GuidanceTests(unittest.TestCase):
    def test_flow_never_valid(self):
        t=TargetTracker(); s=10_000_000_000
        t.update((1,2,3),s)
        f=t.update((1.01,2,3),s+50_000_000,"optical_flow",.9)
        r=evaluate_guidance(f,t.status,s+60_000_000,"base_link")
        self.assertFalse(r.valid)
        self.assertEqual(r.measurement_source,"optical_flow")
    def test_fresh_aruco_valid_and_status_code(self):
        t=TargetTracker(); e=t.update((1,2,3),1_000_000_000)
        self.assertTrue(evaluate_guidance(e,t.status,1_050_000_000,"base_link").valid)
        self.assertEqual(status_to_code(TargetTrackStatus.DEGRADED),5)
if __name__=="__main__": unittest.main()
