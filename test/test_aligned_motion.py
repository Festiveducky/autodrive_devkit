"""Temporal alignment separates repeated sensor packets from actual wheel slip."""

import unittest

import numpy as np

from autodrive_roboracer.local_odometry import TimedBuffer, WheelTracker, aligned_motion_speeds


class AlignedMotionTests(unittest.TestCase):
    def buffers(self, distance=.6):
        wheels, poses = WheelTracker(), TimedBuffer()
        for side in ('left', 'right'):
            for t in (1., 1.05, 1.1, 1.15, 1.2):
                wheels.observe(side, t, 3.*(t-1.)/.06)
        # The final repeated scan has zero instantaneous speed, but the same
        # 0.2-second interval still records the complete physical displacement.
        for t, x in [(1., 0.), (1.05, .25*distance), (1.1, .5*distance),
                     (1.15, distance), (1.2, distance)]:
            poses.add(t, [x, 0., 0.])
        return wheels, poses

    def test_repeated_scan_does_not_reject_moving_wheels(self):
        wheels, poses = self.buffers()
        np.testing.assert_allclose(aligned_motion_speeds(wheels, poses, .06, 1.2), [3., 3.])

    def test_spinning_wheels_against_stationary_scan_still_disagree(self):
        wheels, poses = self.buffers(distance=0.)
        np.testing.assert_allclose(aligned_motion_speeds(wheels, poses, .06, 1.2), [3., 0.])

    def test_missing_stale_and_uncalibrated_evidence_does_not_invent_zero(self):
        wheels, poses = self.buffers()
        for scale, stamp in [(None, 1.2), (.06, 1.05), (.06, 1.5)]:
            self.assertIsNone(aligned_motion_speeds(wheels, poses, scale, stamp))
