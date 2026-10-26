"""Absolute wall-map localization, observability and local-search failure gates."""

import unittest

import numpy as np

from autodrive_roboracer.map_matching import StaticMapMatcher, MapLocalizer
from autodrive_roboracer.track_geometry import TrackMap
from test_local_odometry import points_at


class StaticMapMatchingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        resolution = .025
        rows, cols = np.indices((280, 360))
        x, y = (cols+.5)*resolution-3.5, (rows+.5)*resolution-2.5
        free = (x > -3) & (x < 5) & (y > -2) & (y < 4)
        cls.matcher = StaticMapMatcher(TrackMap(free, resolution, [-3.5, -2.5, 0.]))

    def test_corrects_absolute_pose_using_saved_walls(self):
        truth = np.array([.4, .2, .15])
        result = self.matcher.match(points_at(truth), truth+[.12, -.1, .06])
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.02)
        self.assertLess(result.residual_m, .015)
        self.assertTrue(np.isfinite(result.covariance).all())

    def test_map_updates_correct_drifting_odometry_without_ground_truth_input(self):
        estimator = MapLocalizer(self.matcher, [.2, .1, .1])
        for i in range(12):
            pose = np.array([.2+.05*i, .1, .1+.005*i])
            drifting_odom = pose+[.01*i, -.005*i, .002*i]
            result = estimator.update(points_at(pose), drifting_odom)
            self.assertTrue(result.valid, result.reason)
            np.testing.assert_allclose(result.motion, pose, atol=.02)


    def test_parallel_walls_cannot_certify_longitudinal_position(self):
        points = np.vstack((np.column_stack((np.full(100, -3.), np.linspace(-1, 2, 100))),
                            np.column_stack((np.full(100, 5.), np.linspace(-1, 2, 100)))))
        result = self.matcher.match(points, np.zeros(3))
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'unobservable map geometry')

    def test_consistent_distinct_map_fits_can_recover_an_odometry_offset(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.])
        self.assertTrue(estimator.update(points_at(np.zeros(3)), np.zeros(3)).valid)
        for index in range(1, 4):
            truth = np.array([.05*index, 0., 0.])
            result = estimator.update(points_at(truth), truth+[.22, 0., 0.])
            self.assertEqual(result.valid, index == 3, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.02)

    def test_repeated_packet_does_not_confirm_a_large_correction(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.])
        estimator.update(points_at(np.zeros(3)), np.zeros(3))
        points = points_at(np.array([.05, 0., 0.]))
        for _ in range(5):
            self.assertFalse(estimator.update(points, [.27, 0., 0.]).valid)
        self.assertEqual(estimator.confirmations, 1)

    def test_single_bad_map_fit_is_discarded_without_moving_the_frame(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.])
        estimator.update(points_at(np.zeros(3)), np.zeros(3))
        result = estimator.update(points_at(np.array([.27, 0., 0.])), [.05, 0., 0.])
        self.assertFalse(result.valid)
        np.testing.assert_allclose(estimator.previous_odom, np.zeros(3))
        result = estimator.update(points_at(np.array([.1, 0., 0.])), [.1, 0., 0.])
        self.assertTrue(result.valid)
        self.assertEqual(estimator.confirmations, 0)

    def test_lost_pose_does_not_claim_global_relocalization(self):
        result = self.matcher.match(points_at(np.zeros(3)), [20., 20., 0.])
        self.assertFalse(result.valid)

    def test_unknown_patch_is_blocked_for_planning_but_is_not_a_wall_target(self):
        free = np.zeros((200, 200), dtype=bool)
        free[10:190, 10:190] = True
        occupied = ~free.copy()
        free[80:120, 80:120] = False
        grid = TrackMap(free, .025, occupied=occupied)
        matcher = StaticMapMatcher(grid)
        self.assertFalse(grid.is_free([[2.5, 2.5]])[0])
        self.assertFalse(grid.occupied[100, 100])
        self.assertGreater(np.linalg.norm(matcher.targets-[2.5, 2.5], axis=1).min(), 2.)
