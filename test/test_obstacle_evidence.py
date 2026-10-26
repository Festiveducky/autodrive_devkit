"""Known-wall uncertainty does not suppress separated free-space obstacles."""

import unittest

import numpy as np

from autodrive_roboracer.obstacle_evidence import novel_returns, ObstacleConfirmation
from autodrive_roboracer.track_geometry import TrackMap


class ObstacleEvidenceTests(unittest.TestCase):
    def test_distant_obstacle_needs_two_distinct_consistent_scans(self):
        evidence = ObstacleConfirmation()
        self.assertFalse(evidence.observe(1., [[2., 0.]], np.zeros(2)))
        self.assertFalse(evidence.observe(1., [[2., 0.]], np.zeros(2)))
        self.assertTrue(evidence.observe(1.1, [[2.05, .01]], np.zeros(2)))
        self.assertFalse(evidence.observe(1.2, [], np.zeros(2)))
        self.assertFalse(evidence.observe(1.3, [[2., 0.]], np.zeros(2)))
        self.assertFalse(evidence.observe(2., [[2., 0.]], np.zeros(2)))

    def test_close_obstacle_does_not_wait_for_confirmation(self):
        self.assertTrue(ObstacleConfirmation().observe(1., [[.5, 0.]], np.zeros(2)))

    def test_distant_wall_angular_error_is_not_a_new_obstacle(self):
        free = np.ones((200, 600), dtype=bool)
        free[0] = False
        grid = TrackMap(free, .02)
        # A 0.03 rad angular error at 8 m displaces a wall return by ~0.24 m.
        points = np.array([[8., .24], [2., .05]])
        self.assertEqual(len(novel_returns(grid, points, [0., .5])), 0)

    def test_obstacle_in_free_space_remains_evidence(self):
        free = np.ones((200, 600), dtype=bool)
        free[0] = False
        grid = TrackMap(free, .02)
        points = np.array([[2., .65], [8., .25]])
        np.testing.assert_allclose(novel_returns(grid, points, [0., .65]), [[2., .65]])

    def test_invalid_geometry_cannot_be_silently_ignored(self):
        free = np.ones((200, 200), dtype=bool)
        grid = TrackMap(free, .02)
        with self.assertRaises(ValueError):
            novel_returns(grid, [[np.nan, 0.]], [0., 0.])
        with self.assertRaises(ValueError):
            novel_returns(grid, [[1., 0.]], [0., 0.], yaw_tolerance=.5)
