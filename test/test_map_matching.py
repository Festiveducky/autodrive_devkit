"""Absolute wall-map localization, observability and local-search failure gates."""

import unittest

import numpy as np

from autodrive_roboracer.map_matching import StaticMapMatcher, MapLocalizer, bounded_pose_proposal
from autodrive_roboracer.track_geometry import TrackMap
from test_local_odometry import points_at


class StaticMapMatchingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        resolution = .025
        rows, cols = np.indices((280, 360))
        x, y = (cols+.5)*resolution-3.5, (rows+.5)*resolution-2.5
        free = (x > -3) & (x < 5) & (y > -2) & (y < 4)
        cls.grid = TrackMap(free, resolution, [-3.5, -2.5, 0.])
        cls.matcher = StaticMapMatcher(cls.grid)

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

    def test_explicit_prior_preserves_unobserved_direction_and_corrects_other_modes(self):
        points = np.vstack((np.column_stack((np.full(100, -3.), np.linspace(-1, 2, 100))),
                            np.column_stack((np.full(100, 5.), np.linspace(-1, 2, 100)))))
        result = self.matcher.match(points, [.1, .4, .03], allow_partial=True)
        self.assertTrue(result.valid, result.reason)
        self.assertTrue(result.partial_geometry)
        self.assertAlmostEqual(result.motion[1], .4, delta=.001)
        self.assertAlmostEqual(result.motion[0], 0., delta=.02)
        self.assertAlmostEqual(result.motion[2], 0., delta=.005)
        self.assertGreater(result.covariance[1, 1], 100*result.covariance[0, 0])

    def test_corridor_odometry_continues_then_full_geometry_corrects_distance(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.], allow_partial=True)
        for i in range(10):
            truth = np.array([0., .05*i, 0.])
            walls = np.vstack((np.column_stack((np.full(100, -3.), np.linspace(-1, 2, 100))),
                               np.column_stack((np.full(100, 5.), np.linspace(-1, 2, 100)))))
            points = walls-truth[:2]
            prior = truth+np.array([.005*i, .005*i, .001*i])
            result = estimator.update(points, prior)
            self.assertTrue(result.valid, result.reason)
            self.assertTrue(result.partial_geometry)
            self.assertAlmostEqual(result.motion[0], truth[0], delta=.02)
            self.assertAlmostEqual(result.motion[1], prior[1], delta=.005)
        self.assertGreater(estimator.partial_distance, .4)
        result = estimator.update(points_at(truth), prior)
        self.assertTrue(result.valid, result.reason)
        self.assertFalse(result.partial_geometry)
        np.testing.assert_allclose(result.motion, truth, atol=.02)
        self.assertEqual(estimator.partial_distance, 0.)

    def test_partial_geometry_does_not_accept_empty_or_lost_scans(self):
        self.assertFalse(self.matcher.match(np.zeros((0, 2)), np.zeros(3),
                                            allow_partial=True).valid)
        self.assertFalse(self.matcher.match(points_at(np.zeros(3)), [20., 20., 0.],
                                            allow_partial=True).valid)
        self.assertFalse(self.matcher.match(np.tile([-3., 0.], (100, 1)), np.zeros(3),
                                            allow_partial=True).valid)

    def test_partial_geometry_does_not_assume_the_corridor_is_axis_aligned(self):
        from autodrive_roboracer.local_odometry import rotation
        angle = .7
        matrix = rotation(angle)
        origin = self.grid.origin[:2]@matrix.T
        matcher = StaticMapMatcher(TrackMap(self.grid.free, self.grid.resolution,
                                            [*origin, angle]))
        points = np.vstack((np.column_stack((np.full(100, -3.), np.linspace(-1, 2, 100))),
                            np.column_stack((np.full(100, 5.), np.linspace(-1, 2, 100)))))
        initial = np.r_[matrix@np.array([.1, .4]), angle+.03]
        result = matcher.match(points, initial, allow_partial=True)
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(matrix.T@result.motion[:2], [0., .4], atol=.02)
        self.assertAlmostEqual(result.motion[2], angle, delta=.005)

    def test_gross_minority_returns_cannot_veto_a_consistent_wall_fit(self):
        truth = np.array([.4, .2, .15])
        points = points_at(truth)
        points[::20] *= .90  # Sparse returns fall in front of the mapped walls.
        result = self.matcher.match(points, truth+[.04, -.03, .01])
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.02)
        self.assertGreater(result.raw_residual_m, self.matcher.maximum_residual)
        self.assertLess(result.residual_m, .02)
        self.assertGreater(result.overlap, .9)
        self.assertLess(result.overlap, 1.)

    def test_broadly_wrong_wall_spacing_still_fails_the_residual_gate(self):
        points = np.vstack((np.c_[np.full(100, -3.08), np.linspace(-1., 2., 100)],
                            np.c_[np.full(100, 5.08), np.linspace(-1., 2., 100)],
                            np.c_[np.linspace(-1., 2., 100), np.full(100, -2.08)],
                            np.c_[np.linspace(-1., 2., 100), np.full(100, 4.08)]))
        result = self.matcher.match(points, np.zeros(3), allow_partial=True)
        self.assertFalse(result.valid)
        self.assertGreater(result.residual_m, self.matcher.maximum_residual)

    def test_gross_outlier_majority_cannot_claim_sufficient_inlier_overlap(self):
        points = points_at(np.zeros(3))
        points[:int(.7*len(points))] += 100.
        self.assertFalse(self.matcher.match(points, np.zeros(3), allow_partial=True).valid)

    def corridor_estimator(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.], allow_partial=True)
        walls = np.vstack((np.c_[np.full(100, -3.), np.linspace(-1., 2., 100)],
                           np.c_[np.full(100, 5.), np.linspace(-1., 2., 100)]))
        for y in (0., .1):
            self.assertTrue(estimator.update(walls-[0., y], [0., y, 0.]).valid)
        return estimator

    def test_confirmed_full_geometry_can_recover_accumulated_weak_axis_error(self):
        estimator = self.corridor_estimator()
        for i in range(3):
            truth = np.array([0., .15+.05*i, 0.])
            result = estimator.update(points_at(truth), truth+[0., .43, 0.])
            self.assertEqual(result.valid, i == 2, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.02)
        self.assertEqual(estimator.partial_distance, 0.)

    def test_constrained_match_recovers_in_successive_confirmed_bounded_steps(self):
        estimator = self.corridor_estimator()
        # Isolate the trust-region behavior from the separate NN association gate.
        estimator.matcher = StaticMapMatcher(self.grid, maximum_correspondence=.7)
        walls = np.vstack((np.c_[np.full(200, -3.), np.linspace(-1., 1., 200)],
                           np.c_[np.full(200, 5.), np.linspace(-1., 1., 200)],
                           np.c_[np.linspace(-2., 2., 250), np.full(250, 4.)]))
        for i in range(3):
            truth = np.array([0., .15+.02*i, 0.])
            result = estimator.update(walls-truth[:2], truth+[0., .57, 0.])
            self.assertEqual(result.valid, i == 2, result.reason)
            self.assertTrue(result.at_search_bound)
            self.assertLessEqual(np.linalg.norm(estimator.innovation[:2]), .5)
        self.assertLess(np.linalg.norm(result.motion[:2]-truth[:2]), .11)
        truth[1] += .02
        result = estimator.update(walls-truth[:2], truth+[0., .57, 0.])
        self.assertTrue(result.valid, result.reason)
        self.assertFalse(result.at_search_bound)
        np.testing.assert_allclose(result.motion, truth, atol=.02)

    def test_local_quadratic_bounds_match_independent_constrained_optimizer(self):
        from scipy.optimize import minimize
        hessian = np.array([[4., 1., 2.], [1., 3., -1.], [2., -1., 5.]])
        for gradient in (np.array([-5., 2., -3.]), np.array([-8., 1., -.2])):
            change = np.array([.1, -.1, .02])
            value = bounded_pose_proposal(hessian, gradient, change)

            def objective(x):
                d = x-change
                return .5*d@hessian@d+gradient@d

            independent = minimize(
                objective, np.zeros(3), method='SLSQP',
                jac=lambda x: hessian@(x-change)+gradient,
                bounds=[(None, None), (None, None), (-.25, .25)],
                constraints=[dict(type='ineq', fun=lambda x: .25-x[:2]@x[:2],
                                  jac=lambda x: np.r_[-2*x[:2], 0.])],
                options=dict(ftol=1e-12, maxiter=200))
            self.assertTrue(independent.success, independent.message)
            self.assertLessEqual(np.linalg.norm(value[:2]), .5)
            self.assertLessEqual(abs(value[2]), .25)
            np.testing.assert_allclose(value, independent.x, atol=2e-6)

    def test_weak_axis_recovery_does_not_expand_lateral_or_yaw_gates(self):
        for error in ([.43, 0., 0.], [0., .43, .10]):
            estimator = self.corridor_estimator()
            for i in range(4):
                truth = np.array([0., .15+.03*i, 0.])
                result = estimator.update(points_at(truth), truth+error)
                self.assertFalse(result.valid)
                self.assertEqual(result.reason, 'map innovation exceeds tracking gate')

    def test_long_corridor_scale_drift_is_confirmed_beyond_fixed_half_meter(self):
        # A 30 m corridor provides no forward reference until its end becomes
        # visible. Wheel-scale error grows even while side-wall/yaw fits are good.
        rows, cols = np.indices((720, 200))
        x, y = (cols+.5)*.05-4., (rows+.5)*.05-3.
        grid = TrackMap((x > -3) & (x < 5) & (y > -2) & (y < 30), .05,
                        [-4., -3., 0.])
        estimator = MapLocalizer(StaticMapMatcher(grid), [0., 0., 0.], allow_partial=True)
        side = np.vstack((np.c_[np.full(100, -3.), np.linspace(-1., 2., 100)],
                          np.c_[np.full(100, 5.), np.linspace(-1., 2., 100)]))
        for distance in np.linspace(0., 12., 61):
            result = estimator.update(side, [0., distance*1.07, 0.])
            self.assertTrue(result.valid, result.reason)
            self.assertTrue(result.partial_geometry)
        self.assertGreater(estimator.longitudinal_radius, .8)
        wall = np.vstack((side+[0., 12.],
                          np.c_[np.linspace(-2., 4., 200), np.full(200, 30.)]))
        for i in range(3):
            truth = np.array([0., 12.+.01*i, 0.])
            result = estimator.update(wall-truth[:2], truth+[0., .84, 0.])
            self.assertEqual(result.valid, i == 2, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.03)
        self.assertEqual(estimator.partial_distance, 0.)

    def test_longitudinal_search_keeps_bounds_and_rejects_wrong_geometry(self):
        truth = np.array([.2, .1, .05])
        points = points_at(truth)
        direction = np.array([0., 1.])
        for error, radius in (([0., .8, 0.], .5), ([.3, .8, 0.], 1.2),
                              ([0., .8, .15], 1.2)):
            self.assertIsNone(self.matcher.recover_longitudinal(
                points, truth+error, direction, radius))
        self.assertIsNone(self.matcher.recover_longitudinal(
            points+100., truth, direction, 1.2))
        self.assertIsNone(self.matcher.recover_longitudinal(
            np.empty((0, 2)), truth, direction, 1.2))

    def test_longitudinal_seed_search_rotates_with_the_map_frame(self):
        from autodrive_roboracer.local_odometry import rotation, compose
        transform = np.array([8., -11., .7])
        matrix = rotation(transform[2])
        origin = compose(transform, self.grid.origin)
        matcher = StaticMapMatcher(TrackMap(self.grid.free, self.grid.resolution, origin))
        truth = np.array([.2, .1, .05])
        expected = compose(transform, truth)
        direction = matrix@np.array([0., 1.])
        predicted = expected+np.r_[.8*direction, 0.]
        result = matcher.recover_longitudinal(points_at(truth), predicted, direction, 1.2)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result.motion, expected, atol=.03)

    def test_raster_stair_steps_cannot_lock_odometry_in_a_physical_straight(self):
        from autodrive_roboracer.local_odometry import rotation
        angles = np.linspace(-3*np.pi/4, 3*np.pi/4, 1081)[::3]
        ranges = 1/np.maximum(abs(np.sin(angles)), 1e-9)
        valid = ranges < 10.
        points = np.c_[ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid])]
        for angle in (.031, -.031, .7):
            rows, cols = np.indices((400, 800))
            x, y = (cols+.5)*.05-20., (rows+.5)*.05-10.
            free = abs(y-np.tan(angle)*x) < 1/np.cos(angle)
            grid = TrackMap(free, .05, [-20., -10., 0.])
            localizer = MapLocalizer(StaticMapMatcher(grid), [0., 0., angle], allow_partial=True)
            # With algebraic rank alone, raster ripples look like landmarks and
            # repeatedly pull this same physical straight scan backwards.
            old = MapLocalizer(StaticMapMatcher(grid, minimum_normal_diversity=0.),
                               [0., 0., angle], allow_partial=True)
            for i in range(60):
                pose = np.r_[rotation(angle)@np.array([i*.05, 0.]), angle]
                result = localizer.update(points, pose)
                self.assertTrue(result.valid, result.reason)
                if angle == .031:
                    old_result = old.update(points, pose)
            np.testing.assert_allclose(result.motion[:2], pose[:2], atol=.01)
            self.assertTrue(result.partial_geometry)
            if angle == .031:
                self.assertGreater(np.linalg.norm(old_result.motion[:2]-pose[:2]), .3)

    def test_consistent_distinct_map_fits_can_recover_an_odometry_offset(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.])
        self.assertTrue(estimator.update(points_at(np.zeros(3)), np.zeros(3)).valid)
        for index in range(1, 4):
            truth = np.array([.05*index, 0., 0.])
            result = estimator.update(points_at(truth), truth+[.22, 0., 0.])
            self.assertEqual(result.valid, index == 3, result.reason)
        np.testing.assert_allclose(result.motion, truth, atol=.02)

    def test_requested_one_metre_gate_accepts_a_local_correction_immediately(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.], translation_innovation_gate=1.)
        self.assertTrue(estimator.update(points_at(np.zeros(3)), np.zeros(3)).valid)
        truth = np.array([.05, 0., 0.])
        result = estimator.update(points_at(truth), truth+[.22, 0., 0.])
        self.assertTrue(result.valid, result.reason)
        self.assertEqual(estimator.confirmations, 0)
        np.testing.assert_allclose(result.motion, truth, atol=.02)

    def test_completion_mode_accepts_valid_yaw_correction_without_confirmation(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.], accept_valid_local_fits=True)
        estimator.update(points_at(np.zeros(3)), np.zeros(3))
        truth = np.array([.05, 0., 0.])
        result = estimator.update(points_at(truth), truth+[.12, 0., .12])
        self.assertTrue(result.valid, result.reason)
        self.assertEqual(estimator.confirmations, 0)
        np.testing.assert_allclose(result.motion, truth, atol=.02)
        # An actually failed map fit is still not a pose measurement.
        self.assertFalse(estimator.update(points_at(truth), [20., 20., 0.]).valid)

    def test_borderline_wall_diversity_cannot_clear_an_established_weak_axis(self):
        from autodrive_roboracer.local_odometry import compose, rotation

        class LegacyMatcher(StaticMapMatcher):
            # Reproduce the pre-fix behavior: one threshold for entry and exit.
            def match(self, *args, minimum_normal_diversity=None, **kwargs):
                return super().match(*args, **kwargs)

        x = np.linspace(-3., 3., 150)
        points = np.vstack((np.c_[x, np.ones(150)], np.c_[x, -np.ones(150)]))
        rows, cols = np.mgrid[:120, :400]
        xx, yy = (cols+.5)*.05-10., (rows+.5)*.05-3.
        for angle in (0., .7):
            transform = np.array([4., -7., angle])
            origin = compose(transform, [-10., -3., 0.])
            flat = TrackMap(abs(yy) < 1., .05, origin)
            # Small SLAM/raster wall ripples create 2-5% normal diversity.
            # They must not act as reliable along-track landmarks when the
            # physical scan still contains only parallel straight walls.
            rippled = TrackMap(abs(yy-.06*np.sin(3*xx)) < 1., .05, origin)
            current = MapLocalizer(StaticMapMatcher(flat), transform, allow_partial=True)
            legacy = MapLocalizer(StaticMapMatcher(flat), transform, allow_partial=True)
            self.assertTrue(current.update(points, transform).partial_geometry)
            self.assertTrue(legacy.update(points, transform).partial_geometry)
            current.matcher = StaticMapMatcher(rippled)
            legacy.matcher = LegacyMatcher(rippled)
            for i in range(1, 31):
                prior = compose(transform, [i*.05, 0., 0.])
                result = current.update(points, prior)
                old = legacy.update(points, prior)
                self.assertTrue(result.valid, result.reason)
                self.assertTrue(result.partial_geometry)
            local_result = rotation(angle).T@(result.motion[:2]-transform[:2])
            local_old = rotation(angle).T@(old.motion[:2]-transform[:2])
            self.assertAlmostEqual(local_result[0], 1.5, delta=.01)
            self.assertLess(local_old[0], .2)
            self.assertGreater(current.partial_distance, 1.4)
            self.assertAlmostEqual(current.normal_diversity_threshold, .05)

    def test_repeated_packet_does_not_confirm_a_large_correction(self):
        estimator = MapLocalizer(self.matcher, [0., 0., 0.])
        estimator.update(points_at(np.zeros(3)), np.zeros(3))
        points = points_at(np.array([.05, 0., 0.]))
        for _ in range(5):
            self.assertFalse(estimator.update(points, [.27, 0., 0.]).valid)
        self.assertEqual(estimator.confirmations, 1)

    def test_confirmation_is_independent_of_the_odometry_coordinate_origin(self):
        for origin in (np.array([0., 0., 0.]), np.array([100., -50., 0.])):
            estimator = MapLocalizer(self.matcher, [0., 0., 0.])
            self.assertTrue(estimator.update(points_at(np.zeros(3)), origin).valid)
            for i in range(1, 4):
                # Small yaw variation must not become a large displacement just
                # because the arbitrary odometry origin is a hundred metres away.
                truth = np.array([.05*i, 0., .001*(-1)**i])
                local = origin+np.array([.05*i+.22, 0., 0.])
                result = estimator.update(points_at(truth), local)
                self.assertEqual(result.valid, i == 3, result.reason)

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
