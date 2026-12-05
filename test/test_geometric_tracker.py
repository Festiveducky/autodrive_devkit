"""Geometric comparator: periodic target, input bounds and delayed closed-loop tracking."""

from collections import deque
import math
import unittest
from types import SimpleNamespace

import numpy as np

from autodrive_roboracer.geometric_tracker import GeometricTracker
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from test_track_planning import circle
from autodrive_roboracer.track_geometry import PeriodicPath


class GeometricTests(unittest.TestCase):
    def test_exit_preview_extends_only_for_unwinding_accelerating_bend(self):
        config = MPCConfig(model_mode='kinematic')
        for kind in ('exit', 'constant', 'reversal', 'braking'):
            def at(s):
                s = np.asarray(s)
                k = .7-.5*s if kind != 'constant' else np.full_like(s, .7)
                if kind == 'reversal':
                    k = np.where(s > .7, -.4, k)
                v = 2.+s if kind != 'braking' else 2.-.2*s
                return np.stack((s, s*0), axis=-1), s*0, k, v
            route = SimpleNamespace(at=at, project=lambda *args: (0., 0., 0.))
            results = []
            for gain in (0., .5):
                tracker = GeometricTracker(route, config, exit_lookahead_gain=gain,
                                           curvature_feedforward=True)
                tracker.submit([.165, 0., 0., 1., 0., 0., 0.], [1., 0.],
                               np.array([[0., 0., 0., 2., .7]]), 1)
                results.append(tracker.poll())
            if kind == 'exit':
                self.assertGreater(results[1]['lookahead_m'], results[0]['lookahead_m'])
                self.assertLessEqual(results[1]['lookahead_m'], 1.5*results[0]['lookahead_m'])
            else:
                self.assertEqual(results[1]['lookahead_m'], results[0]['lookahead_m'])
            self.assertEqual(results[1]['command'][0], results[0]['command'][0])
            self.assertEqual(results[1]['feedforward_curvature_1_m'],
                             results[0]['feedforward_curvature_1_m'])

    def test_curve_lookahead_strengthens_tight_turn_feedback_without_changing_gentle_turns(self):
        for radius, speed in ((.8, 2.5), (20., 8.)):
            route = RacingReference(circle(radius), SpeedLimits(maximum=8., friction=3.,
                                    lateral_acceleration=20.))
            config = MPCConfig(model_mode='kinematic', steering_rate=1.5)
            trackers = [GeometricTracker(route, config, curvature_feedforward=True,
                        curve_lookahead_angle=angle) for angle in (0., .8)]
            point, yaw, k, _ = route.at(0.)
            rear = point+np.array([.15, 0.])
            state = np.r_[rear+config.lr*np.array([math.cos(yaw),math.sin(yaw)]),
                          yaw,speed,0.,speed*k,math.atan(.33*k)]
            refs = route.horizon(0.,15,.1,yaw)
            results=[]
            for tracker in trackers:
                tracker.submit(state,[speed,math.atan(.33*k)],refs,1)
                results.append(tracker.poll())
            if radius < 1.:
                self.assertLess(results[1]['lookahead_m'],results[0]['lookahead_m'])
                self.assertGreater(abs(results[1]['steering_requested_rad']),
                                   abs(results[0]['steering_requested_rad']))
            else:
                self.assertEqual(results[1]['lookahead_m'],results[0]['lookahead_m'])
                self.assertEqual(results[1]['command'],results[0]['command'])

    def test_completion_mode_keeps_projecting_after_heading_or_progress_deviation(self):
        from autodrive_roboracer.racing_reference import PathProjectionError
        route = self.make_tracker().route
        point, heading, _, _ = route.at(5.)
        with self.assertRaises(PathProjectionError):
            route.project(point, heading+math.pi, previous=0.)
        original_profile = route.velocity.tobytes()
        route.race_completion_mode = True
        progress, error, _ = route.project(point, heading+math.pi, previous=0.)
        self.assertAlmostEqual(progress, 5., delta=.1)
        self.assertLess(error, .1)
        self.assertEqual(route.velocity.tobytes(), original_profile)

    def test_trust_profile_uses_exact_reference_while_retaining_steering_limits(self):
        tracker = self.make_tracker(speed=3.)
        tracker.trust_speed_profile = True
        state = np.array([8., 5.-.165, -math.pi/2, 0., 0., 0., 0.])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        tracker.submit(state, [0., 0.], refs, 1)
        result = tracker.poll()
        self.assertEqual(result['command'][0], refs[0, 3])
        self.assertLessEqual(abs(result['command'][1]), .0500001)

    def make_tracker(self, speed=2.):
        route = RacingReference(circle(), SpeedLimits(maximum=speed, friction=3.,
                                                      lateral_acceleration=20.))
        config = MPCConfig(model_mode='kinematic', steering_rate=1.)
        return GeometricTracker(route, config)

    def test_first_command_obeys_actual_refresh_period(self):
        tracker = self.make_tracker()
        state = np.array([8., 5.-.165, -math.pi/2, 0., 0., 0., 0.])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        tracker.submit(state, [0., 0.], refs, 1)
        result = tracker.poll()
        self.assertTrue(result['valid'])
        self.assertLessEqual(result['command'][0], .0300001)
        self.assertLessEqual(abs(result['command'][1]), .0500001)
        self.assertTrue(result['steering_rate_limit_active'])
        self.assertFalse(result['steering_angle_limit_active'])
        self.assertIsNone(tracker.poll())

    def test_delayed_noisy_closed_loop_circle(self):
        tracker = self.make_tracker()
        rear, yaw, speed = np.array([8., 5.]), -math.pi/2, 2.
        delta = -math.atan(.33/3.)
        command = np.array([speed, delta])
        queue = deque([command.copy() for _ in range(3)])
        errors = []
        random = np.random.default_rng(21)
        for _ in range(240):
            state = np.array([*(rear+.165*np.array([math.cos(yaw), math.sin(yaw)])),
                              yaw, speed, 0., speed*math.tan(delta)/.33, delta])
            state[:2] += random.normal(0., .01, 2)
            state[2] += random.normal(0., .01)
            phase, error, _ = tracker.route.project(rear, yaw)
            refs = tracker.route.horizon(phase, 15, .1, yaw)
            tracker.submit(state, command, refs, 1)
            command = np.array(tracker.poll()['command'])
            queue.append(command.copy())
            delta = queue.popleft()[1]
            rate = speed*math.tan(delta)/.33
            middle = yaw+.025*rate
            rear += .05*speed*np.array([math.cos(middle), math.sin(middle)])
            yaw += .05*rate
            errors.append(error)
        self.assertLess(max(errors), .12)
        self.assertLess(np.sqrt(np.mean(np.square(errors))), .06)

    def test_steering_slew_uses_elapsed_time_without_changing_speed_ramp(self):
        for elapsed in (0., .03, .1, .15):
            tracker = self.make_tracker()
            state = np.array([8., 5.-.165, -math.pi/2, 0., 0., 0., 0.])
            refs = tracker.route.horizon(0., 15, .1, state[2])
            tracker.submit(state, [0., 0.], refs, 1, steering_dt=elapsed)
            result = tracker.poll()
            self.assertTrue(result['valid'])
            self.assertLessEqual(abs(result['command'][1]), elapsed+1e-9)
            self.assertAlmostEqual(result['command'][0], .03)
            if elapsed == .1:
                self.assertAlmostEqual(result['command'][1], -.1)

    def test_invalid_steering_interval_cannot_generate_a_command(self):
        tracker = self.make_tracker()
        state = np.array([8., 5.-.165, -math.pi/2, 0., 0., 0., 0.])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        for elapsed in (float('nan'), -.01, 10.):
            tracker.submit(state, [0., 0.], refs, 1, steering_dt=elapsed)
            self.assertFalse(tracker.poll()['valid'])

    def test_nonfinite_state_is_rejected(self):
        tracker = self.make_tracker()
        tracker.submit(np.full(7, np.nan), [0., 0.], np.zeros((16, 5)), 1)
        self.assertFalse(tracker.poll()['valid'])

    def test_feedforward_multiplier_preserves_error_feedback(self):
        tracker = self.make_tracker(speed=4.)
        tracker.curvature_feedforward = True
        state = np.array([8.04, 5.-.165, -math.pi/2, 4., 0., 0., -.11])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        tracker.submit(state, [4., -.11], refs, 1)
        a = tracker.poll()
        tracker.feedforward_multiplier = 1.05
        tracker.submit(state, [4., -.11], refs, 1)
        b = tracker.poll()
        self.assertAlmostEqual(b['feedback_curvature_1_m'], a['feedback_curvature_1_m'])
        self.assertAlmostEqual(b['feedforward_curvature_1_m'],
                               1.05*a['feedforward_curvature_1_m'])
        self.assertLess(b['command'][1], a['command'][1])

    def test_straight_feedforward_multiplier_does_not_amplify_correction(self):
        route = SimpleNamespace(project=lambda rear, yaw, progress: (0., .1, 0.),
                                at=lambda s: (np.array([s, 0.]), 0., 0., 4.))
        state = np.array([.165, .1, 0., 4., 0., 0., 0.])
        results = []
        for multiplier in (1., 1.1):
            tracker = GeometricTracker(route, MPCConfig(), curvature_feedforward=True,
                                       feedforward_multiplier=multiplier)
            tracker.submit(state, [4., 0.], np.array([[0., 0., 0., 4., 0.]]), 1)
            results.append(tracker.poll())
        self.assertEqual(results[0]['steering_requested_rad'], results[1]['steering_requested_rad'])
        self.assertNotEqual(results[0]['steering_requested_rad'], 0.)

    def test_yaw_feedback_uses_remaining_steering_authority_without_windup(self):
        tracker = self.make_tracker(speed=4.5)
        tracker.yaw_feedback_gain = .7
        state = np.array([8., 5.-.165, -math.pi/2, 4.5, 0., -.6, -.11])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        tracker.submit(state, [4.5, -.11], refs, 1, measured_yaw_rate=-.6)
        r = tracker.poll()
        self.assertLess(r['yaw_steering_correction_rad'], -.02)
        self.assertLess(r['command'][1], r['geometric_steering_rad'])
        self.assertLessEqual(abs(r['command'][1]), tracker.config.steering_limit)
        tracker.submit(state, [4.5, -.11], refs, 1, measured_yaw_rate=None)
        self.assertEqual(tracker.poll()['yaw_steering_correction_rad'], 0.)

    def test_feedback_reduces_outward_error_with_reduced_turn_response(self):
        from scripts.benchmark_geometric import run
        angle = np.linspace(0, 2*np.pi, 80, endpoint=False)
        route = RacingReference(PeriodicPath(np.c_[4*np.cos(angle), 2*np.sin(angle)]),
                                SpeedLimits(maximum=4., friction=3., lateral_acceleration=20.))
        a = run(route, 4., True, delay=.065, preview=.095, turn_gain=.7)
        b = run(route, 4., True, delay=.065, preview=.095, turn_gain=.7, yaw_feedback=.7)
        self.assertLess(b['first_turn_outward_max_m'], a['first_turn_outward_max_m']*.8)
        self.assertLess(b['rms_m'], a['rms_m'])

    def test_isolated_speed_drop_does_not_reverse_yaw_steering_correction(self):
        tracker = self.make_tracker(speed=4.)
        tracker.yaw_feedback_gain = .7
        state = np.array([8., 5.-.165, -math.pi/2, 4., 0., -1., -.11])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        results = []
        for speed in (4., 4., 2.7, 4.):
            state[3] = speed
            tracker.submit(state, [4., -.11], refs, 1, measured_yaw_rate=-1.)
            results.append(tracker.poll())
        self.assertEqual(results[2]['steering_speed_m_s'], 4.)
        self.assertAlmostEqual(results[2]['yaw_steering_correction_rad'],
                               results[1]['yaw_steering_correction_rad'])

    def test_delay_aware_curvature_reduces_outward_error_on_changing_curvature(self):
        from scripts.benchmark_geometric import run
        angle = np.linspace(0, 2*np.pi, 80, endpoint=False)
        path = PeriodicPath(np.c_[4*np.cos(angle), 2*np.sin(angle)])
        route = RacingReference(path, SpeedLimits(maximum=4., friction=3.,
                                                  lateral_acceleration=20.))
        baseline = run(route, 4., False)
        candidate = run(route, 4., True, preview=.17)
        self.assertLess(candidate['first_turn_outward_max_m'],
                        baseline['first_turn_outward_max_m']*.7)
        self.assertLess(candidate['rms_m'], baseline['rms_m'])

    def test_resume_after_coast_does_not_treat_rolling_car_as_stationary(self):
        tracker = self.make_tracker()
        state = np.array([8., 5.-.165, -math.pi/2, 1.5, 0., 0., 0.])
        refs = tracker.route.horizon(0., 15, .1, state[2])
        tracker.submit(state, [0., 0.], refs, 1)
        self.assertAlmostEqual(tracker.poll()['command'][0], 1.53)

    def test_measured_overspeed_never_ratchets_requested_pace_up(self):
        tracker = self.make_tracker(speed=1.5)
        refs = tracker.route.horizon(0., 15, .1, -math.pi/2)
        for previous in [0., 1.5, 2.]:
            state = np.array([8., 5.-.165, -math.pi/2, 2.2, 0., 0., 0.])
            tracker.submit(state, [previous, 0.], refs, 1)
            self.assertLessEqual(tracker.poll()['command'][0], 1.5)


if __name__ == '__main__':
    unittest.main()
