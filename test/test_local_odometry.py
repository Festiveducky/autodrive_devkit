"""Numerical tests of planar scan matching, lever arms, and encoder validation."""

import math
import unittest

import numpy as np

from autodrive_roboracer.local_odometry import (
    EncoderScale, PointToLineMatcher, TimedBuffer, WheelTracker, body_motion,
    compose, inverse, motion_velocity, scan_points, sensor_motion,
    twist_covariance, integrate_pose, rotation,
)


def room_scan(pose, count=1081):
    """Raycast an asymmetric rectangular room; pose is the LiDAR pose."""
    angles = np.linspace(-3 * math.pi / 4, 3 * math.pi / 4, count)
    directions = np.column_stack((np.cos(angles + pose[2]), np.sin(angles + pose[2])))
    distances = np.full(count, math.inf)
    for axis, low, high in ((0, -3, 5), (1, -2, 4)):
        for wall in (low, high):
            denominator = directions[:, axis]
            valid = np.abs(denominator) > 1e-8
            candidate = np.full(count, math.inf)
            candidate[valid] = (wall - pose[axis]) / denominator[valid]
            other = pose[1 - axis] + candidate * directions[:, 1 - axis]
            low_other, high_other = (-2, 4) if axis == 0 else (-3, 5)
            hit = (candidate > 0) & (other >= low_other) & (other <= high_other)
            distances[hit] = np.minimum(distances[hit], candidate[hit])
    return distances, angles[0], angles[1] - angles[0]


def points_at(pose):
    ranges, start, step = room_scan(pose)
    return scan_points(ranges, start, step, 0.06, 10)


class GeometryTests(unittest.TestCase):
    """Check frame conventions and finite-rotation velocity recovery."""

    def test_transform_inverse(self):
        pose = np.array([1., -2., .4])
        np.testing.assert_allclose(compose(pose, inverse(pose)), [0, 0, 0], atol=1e-12)

    def test_accumulated_pose_and_uncertainty(self):
        pose, covariance = np.zeros(3), np.zeros((3, 3))
        for _ in range(100):
            pose, covariance = integrate_pose(pose, covariance, np.array([.01, 0, 0]),
                                              np.diag([1e-6, 1e-6, 1e-7]))
        np.testing.assert_allclose(pose, [1, 0, 0], atol=1e-12)
        self.assertTrue(np.all(np.linalg.eigvalsh(covariance) > 0))
        self.assertGreater(covariance[1, 1], covariance[0, 0])

    def test_pure_yaw_has_no_rear_axle_translation(self):
        mount = np.array([.2733, 0, .1])
        motion = np.array([0, 0, .15])
        lidar = sensor_motion(motion, mount)
        self.assertGreater(np.linalg.norm(lidar[:2]), .03)
        np.testing.assert_allclose(body_motion(lidar, mount), motion, atol=1e-12)

    def test_logarithm_recovers_constant_twist(self):
        theta = .2
        motion = np.array([math.sin(theta), 1 - math.cos(theta), theta])
        np.testing.assert_allclose(motion_velocity(motion, .2), [1, 0, 1], atol=1e-10)
        with self.assertRaises(ValueError):
            motion_velocity(motion, 0)

    def test_no_return_rays_are_not_obstacles(self):
        points = scan_points([1., math.inf, math.nan, -math.inf, 10., .01],
                             0, .1, .06, 10, stride=1)
        self.assertEqual(points.shape, (1, 2))
        with self.assertRaises(ValueError):
            scan_points([1], 0, 0, .06, 10)


class MatcherTests(unittest.TestCase):
    """Recover metric scan motion and reject unobservable/poor correspondences."""

    def test_stationary_room(self):
        points = points_at(np.zeros(3))
        result = PointToLineMatcher().match(points, points)
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(result.motion, 0, atol=1e-8)

    def test_translation_and_rotation_from_raycast_scans(self):
        pose = np.array([.08, -.02, .025])
        result = PointToLineMatcher().match(points_at(np.zeros(3)), points_at(pose))
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(result.motion, pose, atol=.004)
        self.assertTrue(np.all(np.linalg.eigvalsh(result.covariance) > 0))

    def test_stationary_curves_with_discontinuous_surface_normals(self):
        angles = np.linspace(-2.35, 2.35, 361)
        ranges = 2 + 0.8 * np.sin(3 * angles) + 0.2 * np.cos(9 * angles)
        ranges[40:65] = 8
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))
        result = PointToLineMatcher().match(points, points)
        self.assertTrue(result.valid, result.reason)
        np.testing.assert_allclose(result.motion, 0, atol=1e-12)

    def test_corridor_degeneracy_is_not_false_forward_measurement(self):
        x = np.linspace(-5, 5, 200)
        points = np.vstack((np.column_stack((x, np.ones_like(x))),
                            np.column_stack((x[::-1], -np.ones_like(x)))))
        result = PointToLineMatcher().match(points, points + [.1, 0])
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'degenerate scan geometry')

    def test_disjoint_clouds_and_empty_input(self):
        matcher = PointToLineMatcher()
        points = points_at(np.zeros(3))
        self.assertFalse(matcher.match(points, points + 50).valid)
        self.assertFalse(matcher.match(np.empty((0, 2)), points).valid)
        with self.assertRaises(ValueError):
            PointToLineMatcher(max_residual=0)

    def test_partial_corridor_fit_keeps_wheel_prior_and_inflates_uncertainty(self):
        x = np.linspace(-5, 5, 200)
        points = np.vstack((np.column_stack((x, np.ones_like(x))),
                            np.column_stack((x[::-1], -np.ones_like(x)))))
        truth = np.array([.10, .02, .01])
        current = (points-truth[:2]) @ rotation(truth[2])
        matcher = PointToLineMatcher()
        result = matcher.match(points, current, [.06, 0, 0], allow_partial=True)
        self.assertTrue(result.valid, result.reason)
        self.assertTrue(result.partial_geometry)
        self.assertAlmostEqual(result.motion[0], .06, delta=.002)
        np.testing.assert_allclose(result.motion[1:], truth[1:], atol=.002)
        self.assertGreater(result.covariance[0, 0], 100*result.covariance[1, 1])
        self.assertFalse(matcher.match(points, current, allow_partial=True).valid)

    def test_propagated_twist_covariance_is_positive(self):
        covariance = twist_covariance(np.array([.1, .02, .01]), np.eye(3) * .001,
                                      np.array([.2733, 0, 0]), .1)
        self.assertTrue(np.all(np.linalg.eigvalsh(covariance) > 0))


class InputTests(unittest.TestCase):
    """Never combine out-of-order, gapped, or uncalibrated raw wheel data."""

    def test_interpolation_and_gyro_integration(self):
        buffer = TimedBuffer()
        buffer.add(1, 1.)
        buffer.add(1.1, 2.)
        self.assertAlmostEqual(float(buffer.at(1.05)), 1.5)
        self.assertAlmostEqual(float(buffer.integral(1, 1.1)), .15)
        self.assertFalse(buffer.add(1.05, 3))
        self.assertFalse(buffer.add(1.2, math.nan))
        self.assertIsNone(buffer.at(2))
        buffer.add(2, 1.)
        self.assertIsNone(buffer.integral(1, 2))

    def test_encoder_pair_and_gap(self):
        wheel = WheelTracker()
        for side in ('left', 'right'):
            self.assertIsNone(wheel.observe(side, 1, 0))
        self.assertIsNone(wheel.observe('left', 1.1, 10))
        pair = wheel.observe('right', 1.101, 10)
        self.assertAlmostEqual(pair[1], (100 + 10 / .101) / 2)
        self.assertAlmostEqual(wheel.position(1.1), (10 + 10 * .1 / .101) / 2)
        self.assertIsNone(wheel.observe('left', 2, 0))
        self.assertIsNone(wheel.observe('right', 2.001, 0))

    def test_automatic_scale_comes_from_metric_motion(self):
        scale = EncoderScale()
        self.assertIsNone(scale.scale)
        for _ in range(40):
            scale.observe(.05, 10, [.04, 0, 0])
        self.assertAlmostEqual(scale.scale, .004)
        self.assertLess(scale.relative_spread, 1e-10)

    def test_scale_does_not_fit_stationary_or_turning_data(self):
        scale = EncoderScale()
        for motion in ([0, 0, 0], [.04, .1, 0], [.04, 0, .1]):
            for _ in range(30):
                scale.observe(.05, 10, motion)
        self.assertIsNone(scale.scale)
        configured = EncoderScale(.004)
        configured.observe(.05, 999, [.1, 0, 0])
        self.assertEqual(configured.scale, .004)
        with self.assertRaises(ValueError):
            EncoderScale(-1)

    def test_restored_sensor_calibration_still_learns_from_new_motion(self):
        scale = EncoderScale()
        scale.restore(dict(source='lidar_only', meters_per_encoder_unit=.0041,
                           relative_median_spread=.01))
        self.assertAlmostEqual(scale.scale, .0041)
        self.assertFalse(scale.configured)
        for _ in range(40):
            scale.observe(.05, 10, [.04, 0, 0])
        self.assertAlmostEqual(scale.scale, .004)
        with self.assertRaises(ValueError):
            scale.restore(dict(source='lidar_only', meters_per_encoder_unit=.004,
                               relative_median_spread=.3))
        with self.assertRaises(ValueError):
            EncoderScale(.004).restore(dict(source='lidar_only', meters_per_encoder_unit=.004,
                                            relative_median_spread=.01))

    def test_restored_scale_rejects_drift_but_accepts_consistent_refinement(self):
        scale = EncoderScale()
        scale.restore(dict(source='lidar_only', meters_per_encoder_unit=.004,
                           relative_median_spread=.01))
        for _ in range(60):
            scale.observe(.05, 10, [.08, 0, 0])
        self.assertEqual(scale.scale, .004)
        self.assertFalse(scale.candidate_accepted)
        for _ in range(140):
            scale.observe(.05, 10, [.041, 0, 0])
        self.assertAlmostEqual(scale.scale, .0041)
        self.assertTrue(scale.candidate_accepted)

    def test_racing_conversion_stays_fixed_under_biased_or_slipping_motion(self):
        scale = EncoderScale(refine_restored=False)
        scale.restore(dict(source='lidar_only', meters_per_encoder_unit=.004,
                           relative_median_spread=.01))
        for displacement in (.043, .08, .0):
            for _ in range(100):
                scale.observe(.05, 10, [displacement, 0, 0])
        self.assertEqual(scale.scale, .004)
        self.assertEqual(scale.restored_scale, .004)
        self.assertEqual(len(scale.candidates), 0)

    def test_inconsistent_new_scale_evidence_withholds_wheels(self):
        scale = EncoderScale()
        for _ in range(40):
            scale.observe(.05, 10, [.04, 0, 0])
        self.assertIsNotNone(scale.scale)
        withheld = False
        for i in range(180):
            distance = .02 if (i // 30) % 2 == 0 else .08
            scale.observe(.05, 10, [distance, 0, 0])
            withheld |= scale.scale is None
        self.assertTrue(withheld)


if __name__ == '__main__':
    unittest.main()
