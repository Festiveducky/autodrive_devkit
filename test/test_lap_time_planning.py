"""Geometry-driven timing optimization, independent of a particular track frame."""

import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

from autodrive_roboracer.lap_time_planning import optimize_time_line, timed_path
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.track_geometry import (
    PeriodicPath, PlanningConfig, TrackCorridor, TrackMap, validate_path,
)


def synthetic_corridor(axes=(3., 3.), origin=(0., 0., 0.), clockwise=True):
    angle = np.linspace(0., (-1 if clockwise else 1)*2*np.pi, 48, endpoint=False)
    points = np.c_[5+axes[0]*np.cos(angle), 5+axes[1]*np.sin(angle)]
    a = origin[2]
    rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    ref = PeriodicPath(points@rotation.T+origin[:2])
    heading = ref.evaluate(ref.knots[:-1])[1]
    normals = np.c_[-np.sin(heading), np.cos(heading)]
    y, x = np.mgrid[:200, :200]
    world = np.c_[(x.ravel()+.5)*.05, (y.ravel()+.5)*.05]@rotation.T+origin[:2]
    samples = ref.spline(np.linspace(0., ref.period, 2000, endpoint=False))
    distance = cKDTree(samples).query(world)[0].reshape(200, 200)
    grid = TrackMap(distance < .7, .05, origin)
    corridor = TrackCorridor(ref, normals, np.full(48, .65), np.full(48, .65),
                             ref.points-.65*normals, ref.points+.65*normals,
                             dict(direction='clockwise' if clockwise else 'counterclockwise'))
    return grid, corridor


class TimingLineTests(unittest.TestCase):
    def test_fixed_inputs_reproduce_geometry_and_profile_time(self):
        grid, corridor = synthetic_corridor((3.2, 2.4))
        limits = SpeedLimits(maximum=5., steering_rate=1.)
        results = [optimize_time_line(grid, corridor, PlanningConfig(), limits, np.zeros(48),
                                      max_iterations=1, steering_rate_fraction=1.)
                   for _ in range(2)]
        np.testing.assert_allclose(results[0][0].points, results[1][0].points, atol=1e-9)
        np.testing.assert_allclose(results[0][0].knots, results[1][0].knots, atol=1e-9)
        np.testing.assert_allclose(results[0][1], results[1][1], atol=1e-9)
        self.assertAlmostEqual(results[0][2]['estimated_lap_s'],
                               results[1][2]['estimated_lap_s'], places=9)
        np.testing.assert_allclose(results[0][0].knots, results[0][2]['reference_knots'])

    def test_shorter_circle_can_beat_lower_curvature_with_same_vehicle_limits(self):
        grid, corridor = synthetic_corridor()
        limits = SpeedLimits(maximum=5.5, friction=1., grip_fraction=.95,
                             lateral_acceleration=8.5, acceleration=1.5, deceleration=1.5)
        config = PlanningConfig()
        initial, _ = timed_path(corridor.reference, limits)
        path, _, report = optimize_time_line(
            grid, corridor, config, limits, np.zeros(48), max_iterations=3)
        self.assertTrue(validate_path(grid, path, config)['valid'])
        self.assertTrue(report['optimized'])
        self.assertLess(report['estimated_lap_s'], initial*.99)
        self.assertEqual(report['velocity_limits']['maximum'], 5.5)
        self.assertGreaterEqual(report['planning_steering_rate_budget_rad_s'],
                                report['baseline_planned_steering_rate_rad_s'])
        self.assertLessEqual(report['validation']['planned_steering_rate_rad_s'],
                             report['planning_steering_rate_budget_rad_s']+1e-6)

    def test_different_shape_frame_and_direction_preserve_validation(self):
        for clockwise in (True, False):
            grid, corridor = synthetic_corridor((3.2, 2.4), (2., -3., .7), clockwise)
            limits = SpeedLimits(maximum=5., friction=1., grip_fraction=.95,
                                 lateral_acceleration=8.5, acceleration=1.5, deceleration=1.5)
            path, _, report = optimize_time_line(
                grid, corridor, PlanningConfig(), limits, np.zeros(48), max_iterations=3)
            self.assertTrue(report['validation']['valid'])
            self.assertTrue(validate_path(grid, path, PlanningConfig())['valid'])
            self.assertLessEqual(report['estimated_lap_s'], report['baseline_estimated_lap_s'])
            self.assertLessEqual(report['planning_steering_rate_budget_rad_s'],
                                 report['hardware_steering_rate_rad_s'])
            self.assertLess(np.linalg.norm(path.spline(0)-path.spline(path.period)), 1e-9)

    def test_incompatible_initial_tracking_limits_are_not_silently_exported(self):
        grid, corridor = synthetic_corridor()
        with self.assertRaisesRegex(ValueError, 'tracking angle/rate'):
            optimize_time_line(grid, corridor, PlanningConfig(), SpeedLimits(),
                               np.zeros(48), steering_limit=.02)

    def test_reserved_steering_rate_is_used_by_the_objective_speed_envelope(self):
        grid, corridor = synthetic_corridor((3.2, 2.4))
        limits = SpeedLimits(maximum=5., friction=1., grip_fraction=.95,
                             lateral_acceleration=8.5, acceleration=1.5, deceleration=1.5,
                             steering_rate=1.)
        path, _, report = optimize_time_line(
            grid, corridor, PlanningConfig(), limits, np.zeros(48), max_iterations=1,
            steering_rate_fraction=.5)
        actual_limits = SpeedLimits(**report['velocity_limits'])
        self.assertLessEqual(actual_limits.steering_rate,
                             report['planning_steering_rate_budget_rad_s'])
        self.assertAlmostEqual(timed_path(path, actual_limits)[0], report['estimated_lap_s'])

    def test_inexact_solver_step_cannot_bypass_corridor_or_dense_validation(self):
        grid, corridor = synthetic_corridor()
        solver = SimpleNamespace(setup=lambda **kwargs: None, solve=lambda **kwargs:
                                 SimpleNamespace(x=np.full(176, 1000.), info=SimpleNamespace(
                                     status_val=7, status='maximum iterations reached')))
        with patch('autodrive_roboracer.lap_time_sqp.osqp.OSQP', return_value=solver):
            path, offsets, report = optimize_time_line(
                grid, corridor, PlanningConfig(), SpeedLimits(), np.zeros(48), max_iterations=1)
        self.assertTrue(report['fallback_used'])
        np.testing.assert_array_equal(offsets, np.zeros(48))
        self.assertTrue(validate_path(grid, path, PlanningConfig())['valid'])
