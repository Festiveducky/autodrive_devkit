"""Sprint geometry, periodic grip feasibility, and launcher selection."""

from dataclasses import replace
import unittest

import numpy as np

from autodrive_roboracer.racing_reference import SpeedLimits, speed_profile
from autodrive_roboracer.racing_manager import command
from autodrive_roboracer.lap_time_sqp import optimize_time_line, timed_path
from autodrive_roboracer.track_geometry import PlanningConfig, validate_path
from test_lap_time_planning import synthetic_corridor
from autodrive_roboracer.straight_sprint import straight_metrics


class SprintTests(unittest.TestCase):
    def test_route_reserves_steering_slew_without_reducing_straight_cap(self):
        s=np.arange(800)*.05
        limits=SpeedLimits(maximum=12.,friction=3.,grip_fraction=.95,
            lateral_acceleration=20.,acceleration=3.5,deceleration=4.5,
            steering_rate=1.,steering_rate_fraction=.7,strategy='minimum_time')
        k=.5*np.sin(2*np.pi*s/2.)
        v=speed_profile(s,k,40.,limits)
        delta=np.arctan(limits.wheelbase*k)
        rate=np.maximum(v,np.roll(v,-1))*abs(np.roll(delta,-1)-delta)/.05
        self.assertLessEqual(max(rate),.7000001)
        self.assertEqual(limits.steering_rate,1.)
        np.testing.assert_array_equal(speed_profile(s,k*0,40.,limits),np.full(len(s),12.))

    def test_longest_straight_joins_across_seam(self):
        s = np.arange(10.)
        k = np.array([0., 0., 1., 1., 0., 0., 1., 1., 0., 0.])
        result = straight_metrics(s, k, np.ones(10), 10.)
        self.assertEqual(result['longest_straight_m'], 3.)
        self.assertEqual(result['total_straight_m'], 4.)
        self.assertEqual(straight_metrics(s, k*0, np.ones(10), 10.)['longest_straight_m'], 10.)
    def test_periodic_profile_uses_straights_and_respects_segment_friction(self):
        s = np.arange(400)*.05
        k = np.zeros(400)
        k[:35] = .8
        k[180:215] = -.65
        limits = SpeedLimits(maximum=8., friction=.8, grip_fraction=.9,
                             lateral_acceleration=5., acceleration=2., deceleration=1.5,
                             steering_rate=1., strategy='straight_sprint')
        v = speed_profile(s, k, 20., limits)
        ds = .05
        acceleration = (np.roll(v, -1)**2-v*v)/(2*ds)
        bend = np.maximum(abs(k), abs(np.roll(k, -1)))
        lateral = np.maximum(v, np.roll(v, -1))**2*bend
        self.assertLessEqual(np.max(acceleration), limits.acceleration+1e-7)
        self.assertLessEqual(np.max(-acceleration), limits.deceleration+1e-7)
        self.assertLessEqual(np.max(acceleration**2+lateral**2),
                             (limits.friction*9.81*limits.grip_fraction)**2+1e-7)
        steering = np.arctan(limits.wheelbase*k)
        slew = abs(np.roll(steering, -1)-steering)/ds*np.maximum(v, np.roll(v, -1))
        self.assertLessEqual(slew.max(), limits.steering_rate+1e-7)
        self.assertGreater(v[100], v[10]+.5)
        self.assertLess(v[-1], v[100])
        # No special phase, start line, or direction can change the envelope.
        rolled = speed_profile(s, np.roll(k, 73), 20., limits)
        np.testing.assert_allclose(rolled, np.roll(v, 73), atol=1e-7)

    def test_joint_reachability_recovers_acceleration_from_unreachable_grip_cap(self):
        s = np.arange(200)*.1
        k = .3+.2*np.sin(s)**2
        limits = SpeedLimits(maximum=8., friction=.8, grip_fraction=.9,
                             lateral_acceleration=9., acceleration=2., deceleration=1.5)
        old = speed_profile(s, k, 20., limits)
        new = speed_profile(s, k, 20., replace(limits, strategy='straight_sprint'))
        self.assertGreater(new.mean(), old.mean())

    def test_sprint_optimizer_returns_dense_safe_non_slower_line(self):
        grid, corridor = synthetic_corridor((3.2, 2.4), (2., -3., .7), False)
        limits = SpeedLimits(maximum=5., friction=1., grip_fraction=.95,
                             lateral_acceleration=6., acceleration=2., deceleration=1.5,
                             steering_rate=1., strategy='straight_sprint')
        path, _, report = optimize_time_line(
            grid, corridor, PlanningConfig(), limits, np.zeros(48),
            max_iterations=2, steering_rate_fraction=1., straight_sprint=True)
        self.assertTrue(validate_path(grid, path, PlanningConfig())['valid'])
        self.assertEqual(report['planner'], 'straight_line_sprint_sqp')
        self.assertLessEqual(report['estimated_lap_s'], report['baseline_estimated_lap_s'])
        self.assertAlmostEqual(timed_path(path, SpeedLimits(**report['velocity_limits']))[0],
                               report['estimated_lap_s'])

    def test_launcher_propagates_selection_and_keeps_original_default(self):
        self.assertIn('path_generator:=original', command('map', 'track_1', 3, '', '/tmp/run'))
        self.assertIn('path_generator:=straight_sprint',
                      command('map', 'track_1', 3, '', '/tmp/run', 'straight_sprint'))
        with self.assertRaises(ValueError):
            command('map', 'track_1', 3, '', '/tmp/run', 'invalid')


if __name__ == '__main__':
    unittest.main()
