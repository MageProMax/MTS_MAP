import math
import unittest
from alignment_monitor import StationaryCalibration


class AlignmentStabilityTests(unittest.TestCase):
    def test_short_stationary_burst_does_not_calibrate(self):
        monitor=StationaryCalibration()
        for i in range(11):
            transform,status=monitor.observe(i*.5,(1.,2.,0.))
            self.assertIsNone(transform)
        self.assertFalse(status['valid'])

    def test_drift_is_rejected_then_settled_window_accepted(self):
        monitor=StationaryCalibration()
        for i in range(41):
            transform,status=monitor.observe(i*.5,(1.+i*.02,2.,0.))
        self.assertIsNone(transform)
        for i in range(41,74):
            transform,status=monitor.observe(i*.5,(1.8,2.,0.))
        self.assertEqual(transform,(1.8,2.,0.))
        self.assertGreaterEqual(status['stationary_duration_s'],15.)

    def test_gap_rollback_and_angle_wrap(self):
        monitor=StationaryCalibration(min_samples=3,duration_s=1.)
        for i,a in enumerate((math.pi-.01,-math.pi+.01,math.pi)):
            transform,_=monitor.observe(i*.5,(0.,0.,a))
        self.assertIsNotNone(transform)
        self.assertIsNone(monitor.observe(4.,(0.,0.,0.))[0])
        self.assertIsNone(monitor.observe(0.,(0.,0.,0.))[0])
