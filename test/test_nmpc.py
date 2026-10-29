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
    rk4_step, actuator_angle_at,
    coasting_steering,
)
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits, speed_profile
from autodrive_roboracer.mpc_worker import SolverWorker
from autodrive_roboracer.track_geometry import PeriodicPath, PlanningConfig, TrackMap
from test_track_planning import ring, circle
from autodrive_roboracer.realtime_mpc import RealtimeMPC


class OptimizerTests(unittest.TestCase):
    def test_obstacle_guard_can_be_disabled_without_using_scan_inputs(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = SimpleNamespace(lidar_obstacle_guard=False)
        self.assertIsNone(NMPCTrackerNode.obstacle_reason(node, np.zeros(7)))

    def test_coasting_hold_is_bounded_and_never_survives_stop_or_stale_sensors(self):
        self.assertEqual(coasting_steering(True, True, 1., 1.1, -.2), -.2)
        self.assertEqual(coasting_steering(True, True, 1., 1.3, -.2), 0.)
        self.assertEqual(coasting_steering(False, True, 1., 1.1, -.2), 0.)
        self.assertEqual(coasting_steering(True, False, 1., 1.1, -.2), 0.)
        self.assertEqual(coasting_steering(True, True, 2., 1.1, -.2), 0.)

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
        self.assertLessEqual(result['command'][0], .03001)
        self.assertLessEqual(abs(result['command'][1]), .07501)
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

    def test_fractional_input_delay_uses_queued_commands_first(self):
        model = self.optimizer
        n = model.config.horizon
        commands = np.ones((n, 2))
        effective = model.effective_inputs(commands, np.zeros((model.queue_count, 2)))
        np.testing.assert_allclose(effective[0], 0.)
        np.testing.assert_allclose(effective[1], .2)
        np.testing.assert_allclose(effective[2:], 1.)
        state = np.array([8., 5.-.165, -math.pi/2, 0, 0, 0, 0])
        predicted = model.rollout(state, commands)
        np.testing.assert_allclose(predicted[1], state)

    def test_soft_uncertainty_buffer_keeps_hard_body_clearance(self):
        config = MPCConfig(horizon=6, solve_deadline=1., model_mode='kinematic',
                           clearance_slack_max=.08)
        model = RealtimeMPC(ring(), PlanningConfig(), config)
        state = np.array([8.63, 5.-.165, -math.pi/2, 0, 0, 0, 0])
        phase, _, _ = self.reference.project([8.63, 5.], -math.pi/2)
        result = model.solve(state, np.zeros(2), self.reference.horizon(phase, 6, .1, -math.pi/2))
        self.assertTrue(result['valid'], result)
        self.assertGreaterEqual(result['clearance_m'], .079)
        self.assertGreater(result['preferred_clearance_violation_m'], 0.)
        self.assertAlmostEqual(result['hard_clearance_m'], .08)

    def test_high_speed_obstacle_between_shooting_nodes_is_rejected(self):
        from autodrive_roboracer.track_geometry import footprint_world, footprint_offsets
        free = np.ones((600, 600), dtype=bool)
        free[100, 82] = False  # At x=1.65 m, between two nonoverlapping body poses.
        grid, vehicle = TrackMap(free, .02), PlanningConfig()
        config = MPCConfig(horizon=6, dt=.2, model_mode='kinematic', solve_deadline=1.)
        model = RealtimeMPC(grid, vehicle, config)
        state = np.array([1.+config.lr, 2., 0., 5., 0., 0., 0.])
        controls = np.tile([5., 0.], (6, 1))
        queued = np.tile([5., 0.], (model.queue_count, 1))
        states = model.rollout(state, controls, queued)
        rear = states[:, :2]-[config.lr, 0.]
        node_bodies = footprint_world(rear, states[:, 2], footprint_offsets(vehicle, dense=True))
        self.assertGreater(grid.clearance(node_bodies).min(), .16)
        refs = np.zeros((7, 5))
        refs[:, 3] = 5.
        valid, _, clearance = model.feasible(states, controls, [5., 0.], refs, queued)
        self.assertFalse(valid)
        self.assertEqual(clearance, 0.)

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
    def test_obstacle_preview_handles_seam_range_and_body_corners(self):
        from autodrive_roboracer.track_geometry import footprint_world, footprint_offsets
        reference = RacingReference(circle(), SpeedLimits())
        vehicle = PlanningConfig()
        p, h, _, _ = reference.at(2.)
        body = footprint_world(p[None], np.array([h]), footprint_offsets(vehicle))[0]
        for point in body:
            self.assertTrue(reference.has_preview_obstacle(point[None], 1., 2., vehicle))
        p, _, _, _ = reference.at(.1)
        self.assertTrue(reference.has_preview_obstacle(p[None], reference.length-.1, .5, vehicle))
        p, _, _, _ = reference.at(6.)
        self.assertFalse(reference.has_preview_obstacle(p[None], 1., 2., vehicle))

    def test_launch_preview_does_not_run_ahead_at_target_speed(self):
        reference = RacingReference(circle(), SpeedLimits(maximum=1.5, acceleration=1.2))
        p, yaw, _, _ = reference.at(0.)
        preview = reference.horizon(0., 15, .1, float(yaw), 0., 0.)
        self.assertLess(np.linalg.norm(preview[1, :2]-p), .01)
        self.assertLess(np.linalg.norm(preview[-1, :2]-p), 1.1)
        self.assertGreater(preview[0, 3], 1.4)

    def test_race_speed_capacity_does_not_remove_mapping_default_limit(self):
        from autodrive_roboracer.mapping_controller import SpeedConfig
        with self.assertRaises(ValueError):
            SpeedConfig(target_speed=6.)
        self.assertEqual(SpeedConfig(target_speed=6., speed_ceiling=12.).target_speed, 6.)
        self.assertEqual(SpeedLimits(maximum=8.).maximum, 8.)
        with self.assertRaises(ValueError):
            MPCConfig(grip_fraction=1.01)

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

    def test_steering_slew_cap_wraps_and_preserves_acceleration_limits(self):
        s = np.linspace(0., 20., 200, endpoint=False)
        k = np.sin(2*np.pi*s/20.)*.5
        k[:3] = 1.2  # Sharp transition straddles the periodic seam.
        limits = SpeedLimits(maximum=4., friction=2., grip_fraction=.9,
                             lateral_acceleration=15., acceleration=1.5,
                             deceleration=1., steering_rate=1., wheelbase=.33)
        v = speed_profile(s, k, 20., limits)
        delta = np.arctan(limits.wheelbase*k)
        slew = abs(np.roll(delta, -1)-delta)/.1*np.maximum(v, np.roll(v, -1))
        self.assertLessEqual(slew.max(), limits.steering_rate+1e-8)
        self.assertLess(v[-1], limits.maximum)
        difference = np.roll(v, -1)**2-v*v
        self.assertTrue(np.all(difference <= 2*limits.acceleration*.1+1e-8))
        self.assertTrue(np.all(-difference <= 2*limits.deceleration*.1+1e-8))
        self.assertTrue(np.isfinite(v).all())
        self.assertGreater(v.min(), 0.)

    def test_constant_curvature_does_not_add_a_steering_slew_slowdown(self):
        s = np.arange(100)*.1
        plain = SpeedLimits(maximum=4.)
        slew = SpeedLimits(maximum=4., steering_rate=1.)
        np.testing.assert_allclose(speed_profile(s, np.full(100, .3), 10., plain),
                                   speed_profile(s, np.full(100, .3), 10., slew))

    def test_speed_preview_slows_before_corner_and_wraps_without_early_acceleration(self):
        route = RacingReference.__new__(RacingReference)
        route.s, route.length = np.arange(10.), 10.
        route.velocity = np.array([2., 3., 4., 5., 5., 5., 5., 5., 5., 4.])
        self.assertAlmostEqual(route.preview_speed(9., 4., .25), 2.)
        self.assertAlmostEqual(route.preview_speed(0., 4., .25), 2.)
        self.assertAlmostEqual(route.preview_speed(8., 4., 0.), 5.)
        self.assertLessEqual(route.preview_speed(8., 4., .5), 2.)
        with self.assertRaises(ValueError):
            route.preview_speed(0., float('nan'), .25)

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
    def test_short_state_prediction_does_not_round_up_to_25_ms(self):
        config = MPCConfig(model_mode='kinematic')
        state = np.array([0., 0., 0., 1., 0., 0., 0.])
        predicted = np.array(rk4_step(state, [1., 0.], config, .003)).ravel()
        self.assertAlmostEqual(predicted[0], .003)

    def test_steering_is_sampled_at_pose_time_and_predicted_causally(self):
        from autodrive_roboracer.local_odometry import TimedBuffer
        samples = TimedBuffer()
        samples.add(1., 0.)
        samples.add(1.1, .3)
        config = MPCConfig()
        self.assertEqual(actuator_angle_at(1., samples, [], config), 0.)
        self.assertAlmostEqual(actuator_angle_at(1.05, samples, [], config), .15)
        angle = actuator_angle_at(1.15, samples, [(0., np.zeros(2))], config)
        self.assertAlmostEqual(angle, .3*np.exp(-.05/config.steering_time_constant))
        self.assertIsNone(actuator_angle_at(2., samples, [], config))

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
        with self.assertRaises(ValueError):
            MPCConfig(model_mode='unknown')
        with self.assertRaises(ValueError):
            MPCConfig(clearance_slack_max=.11)

    def test_kinematic_mode_preserves_rear_axle_no_slip_geometry(self):
        x = np.array([0., 0., .4, 2., -.3, .8, .15])
        config = MPCConfig(model_mode='kinematic')
        derivative = np.array(bicycle_rhs(x, [2., .15], config)[0]).ravel()
        rear_v = derivative[:2]+config.lr*derivative[2]*np.array([np.sin(x[2]), -np.cos(x[2])])
        np.testing.assert_allclose(rear_v, 2*np.array([np.cos(x[2]), np.sin(x[2])]))
        self.assertAlmostEqual(derivative[2], 2*np.tan(.15)/.33)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS parameter types')
    def test_rolling_pace_update_preserves_path_and_bounds_increase(self):
        from rclpy.parameter import Parameter
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        reference = RacingReference(circle(), SpeedLimits(maximum=1.))
        original_path = reference.path
        node = SimpleNamespace(config=MPCConfig(), enabled=True, pace=1.,
                               input_health=lambda: None, last_solution={}, route=reference,
                               get_logger=Mock())
        result = NMPCTrackerNode.update_pace(node, [Parameter('pace', value=1.5)])
        self.assertTrue(result.successful)
        self.assertIs(node.route.path, original_path)
        self.assertEqual(node.pace, 1.5)
        self.assertFalse(NMPCTrackerNode.update_pace(
            node, [Parameter('pace', value=2.5)]).successful)
        self.assertFalse(NMPCTrackerNode.update_pace(
            node, [Parameter('pace', value=1.)]).successful)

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
