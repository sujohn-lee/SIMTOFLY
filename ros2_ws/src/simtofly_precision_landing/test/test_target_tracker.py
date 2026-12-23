import unittest
from simtofly_precision_landing.target_tracker import TargetTracker, TargetTrackStatus
class TargetTrackerTests(unittest.TestCase):
    def setUp(self): self.tracker=TargetTracker(max_innovation_m=.8)
    def test_aruco_initializes(self):
        e=self.tracker.update((1,2,3),1_000_000_000)
        self.assertEqual(e.status,TargetTrackStatus.TRACKING)
    def test_flow_cannot_initialize(self):
        self.assertIsNone(self.tracker.update((1,2,3),1_000_000_000,"optical_flow",.9))
    def test_flow_degraded_and_aruco_reanchors(self):
        self.tracker.update((0,0,0),1_000_000_000)
        f=self.tracker.update((.1,0,0),1_100_000_000,"optical_flow",.9)
        self.assertEqual(f.status,TargetTrackStatus.DEGRADED)
        a=self.tracker.update((.2,0,0),1_200_000_000,"aruco",.95)
        self.assertEqual(a.status,TargetTrackStatus.TRACKING)
    def test_duplicate_stamp_rejected(self):
        self.tracker.update((0,0,0),1_000_000_000)
        self.assertIsNone(self.tracker.update((.1,0,0),1_000_000_000))
    def test_flow_cannot_reinitialize_after_gap(self):
        self.tracker.update((0,0,0),1_000_000_000)
        e=self.tracker.update((2,0,0),1_600_000_000,"optical_flow",.9)
        self.assertEqual(e.status,TargetTrackStatus.LOST)
if __name__=="__main__": unittest.main()
