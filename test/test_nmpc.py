"""Reference wrap, friction/acceleration limits, bicycle dynamics, and worker expiry."""

import math
import importlib.util
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch
import unittest

import casadi as ca
import numpy as np

from autodrive_roboracer.nonlinear_mpc import (
    MPCConfig, NonlinearMPC, bicycle_rhs, integrate, normalized_steering, measured_steering,
)
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits, speed_profile
from autodrive_roboracer.mpc_worker import SolverWorker
from autodrive_roboracer.track_geometry import PeriodicPath, PlanningConfig
from test_track_planning import ring, circle
from autodrive_roboracer.realtime_mpc import RealtimeMPC


class OptimizerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = MPCConfig(horizon=6, solve_deadline=1.)
        cls.optimizer = NonlinearMPC(ring(), PlanningConfig(), cls.config)
        cls.reference = RacingReference(circle(), SpeedLimits())

    def test_real_solver_feasible_trajectory_and_rate_bounds(self):
        state = np.array([8., 5.-.165, -math.pi/2, 0, 0, 0, 0])
        s, _, _ = self.reference.project([8., 5.], -math.pi/2)
        result = self.optimizer.solve(state, np.zeros(2),
                                      self.reference.horizon(s, 6, .1, -math.pi/2))
        self.assertTrue(result['valid'], result)
        self.assertLess(result['constraint_violation'], .001)
        self.assertGreater(result['clearance_m'], .16)
        self.assertLessEqual(result['command'][0], .06001)
        self.assertLessEqual(abs(result['command'][1]), .15001)
        predicted = np.array(result['prediction'])
        np.testing.assert_allclose(predicted[0], state)

    def test_invalid_inputs_cannot_leave_a_warm_command(self):
        self.optimizer.warm = np.ones(3)
        result = self.optimizer.solve(np.full(7, np.nan), np.zeros(2), np.zeros((7, 5)))
        self.assertFalse(result['valid'])
        self.assertNotIn('command', result)
        self.assertIsNone(self.optimizer.warm)


class RealtimeOptimizerTests(OptimizerTests):
    @classmethod
    def setUpClass(cls):
        cls.config = MPCConfig(horizon=6, solve_deadline=1.)
        cls.optimizer = RealtimeMPC(ring(), PlanningConfig(), cls.config)
        cls.reference = RacingReference(circle(), SpeedLimits())

    def test_late_feasible_iterate_is_only_a_seed_not_a_command(self):
        state = np.array([8., 5.-.165, -math.pi/2, 0, 0, 0, 0])
        s, _, _ = self.reference.project([8., 5.], -math.pi/2)
        with patch('autodrive_roboracer.realtime_mpc.time.monotonic',
                   side_effect=[0., .01, .02, 2.]):
            result = self.optimizer.solve(state, np.zeros(2),
                                          self.reference.horizon(s, 6, .1, -math.pi/2))
        self.assertFalse(result['valid'])
        self.assertEqual(result['failure_kind'], 'deadline')
        self.assertNotIn('command', result)
        self.assertIsNotNone(self.optimizer.warm)


class ReferenceTests(unittest.TestCase):
    def test_periodic_braking_before_seam(self):
        s = np.linspace(0, 20, 200, endpoint=False)
        k = np.zeros(200)
        k[:5] = 2.
        limits = SpeedLimits(maximum=2.)
        v = speed_profile(s, k, 20, limits)
        self.assertLess(v[-1], 1.)
        self.assertLessEqual(np.max(v*v*np.abs(k)), .8+1e-8)
        difference = np.roll(v, -1)**2-v*v
        self.assertTrue(np.all(difference <= 2*.6*.1+1e-8))
        self.assertTrue(np.all(-difference <= 2*.25*.1+1e-8))

    def test_combined_grip_reserve(self):
        s = np.linspace(0, 10, 100, endpoint=False)
        k = np.sin(s)**2*2
        limits = SpeedLimits(maximum=2, friction=.15)
        v = speed_profile(s, k, 10, limits)
        a = (np.roll(v, -1)**2-v*v)/.2
        lateral = np.maximum(v, np.roll(v, -1))**2*np.maximum(abs(k), np.roll(abs(k), -1))
        self.assertTrue(np.all(a*a+lateral*lateral <= (.15*9.81*.5)**2+1e-6))

    def test_projection_and_horizon_wrap(self):
        theta = np.linspace(0, -2*math.pi, 80, endpoint=False)
        path = PeriodicPath(np.column_stack((3*np.cos(theta), 3*np.sin(theta))))
        reference = RacingReference(path, SpeedLimits())
        p, yaw, _, _ = reference.at(reference.length-.03)
        progress, error, _ = reference.project(p, float(yaw), reference.length-.04)
        self.assertLess(error, .05)
        horizon = reference.horizon(progress, 15, .1, float(yaw))
        self.assertTrue(np.isfinite(horizon).all())
        self.assertLess(np.max(np.abs(np.diff(horizon[:, 2]))), .1)


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        x, u = ca.SX.sym('x', 7), ca.SX.sym('u', 2)
        cls.model = ca.Function('test_model', [x, u], [bicycle_rhs(x, u, MPCConfig())[0]])
        cls.step = ca.Function('test_step', [x, u], [integrate(x, u, MPCConfig())])

    def test_standstill_finite_and_no_sideways_launch(self):
        derivative = np.array(self.model(np.zeros(7), [.6, .2])).ravel()
        self.assertTrue(np.isfinite(derivative).all())
        np.testing.assert_allclose(derivative[:3], 0)
        self.assertGreater(derivative[3], 0)

    def test_reflection_symmetry(self):
        x = np.array([1, 2, .3, .8, .05, .2, .1])
        sign = np.array([1, -1, -1, 1, -1, -1, -1])
        left = np.array(self.model(x, [.9, .15])).ravel()
        right = np.array(self.model(x*sign, [.9, -.15])).ravel()
        np.testing.assert_allclose(right, left*sign, atol=1e-10)

    def test_no_reverse_from_coasting(self):
        state = np.array([0, 0, 0, .5, 0, 0, 0.])
        for _ in range(100):
            state = np.array(self.step(state, [0, 0])).ravel()
        self.assertGreaterEqual(state[3], -1e-6)
        self.assertLess(state[3], .01)

    def test_invalid_configuration(self):
        with self.assertRaises(ValueError):
            MPCConfig(friction=0)

    def test_command_and_feedback_use_different_units(self):
        config = MPCConfig()
        self.assertAlmostEqual(normalized_steering(.26, config), .5)
        self.assertAlmostEqual(measured_steering(.26, config), .2522)
        self.assertEqual(normalized_steering(2., config), 1.)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message types')
    def test_stop_history_records_published_coasting_not_previous_solver_request(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        clock = Mock()
        clock.now.return_value.nanoseconds = 1000000000
        node = SimpleNamespace(command_history=deque(), previous_command=np.array([.6, .2]),
                               enabled=True, config=MPCConfig(), get_clock=lambda: clock,
                               steer_pub=Mock(), throttle_pub=Mock())
        NMPCTrackerNode.publish(node, 0., 0.)
        np.testing.assert_array_equal(node.previous_command, [0., 0.])
        np.testing.assert_array_equal(node.command_history[-1][1], [0., 0.])
        NMPCTrackerNode.publish(node, 0., .5, .6)
        np.testing.assert_allclose(node.previous_command, [.6, .26])

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message types')
    def test_arming_rejects_pose_outside_validated_clearance(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = SimpleNamespace(input_health=lambda: None, worker=SimpleNamespace(ready=True),
                               state=lambda: np.zeros(7), config=MPCConfig(),
                               vehicle=PlanningConfig(), grid=Mock(), enabled=False)
        node.grid.clearance.return_value = np.array([.11])
        response = NMPCTrackerNode.enable(node, SimpleNamespace(data=True),
                                          SimpleNamespace(success=None, message=''))
        self.assertFalse(response.success)
        self.assertIn('reset/relocalize', response.message)
        self.assertFalse(node.enabled)

    def test_worker_timeout_terminates_not_replays(self):
        worker = SolverWorker.__new__(SolverWorker)
        worker.connection = Mock()
        worker.connection.poll.return_value = False
        worker.process = Mock()
        worker.process.is_alive.return_value = True
        worker.ready = worker.busy = True
        worker.error = None
        worker.sent, worker.timeout = 1., .2
        with patch('autodrive_roboracer.mpc_worker.time.monotonic', return_value=1.3):
            self.assertIsNone(worker.poll())
        self.assertFalse(worker.ready)
        self.assertIn('deadline', worker.error)
        worker.process.terminate.assert_called_once()


if __name__ == '__main__':
    unittest.main()
