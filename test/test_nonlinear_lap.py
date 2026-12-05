"""Offline OCP constraints, periodic rolling laps, and rejected NLP proposals."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from autodrive_roboracer.nonlinear_lap import optimize_nonlinear_lap, segment_dynamics
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import PlanningConfig, validate_path
from autodrive_roboracer.lap_time_sqp import timed_path
from autodrive_roboracer.mapping_controller import SpeedConfig, SpeedController
from autodrive_roboracer.geometric_tracker import GeometricTracker, rolling_recovery_reference
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from test_lap_time_planning import synthetic_corridor


def limits():
    return SpeedLimits(maximum=6., friction=1., grip_fraction=.95,
                       lateral_acceleration=6., acceleration=2., deceleration=1.5,
                       steering_rate=1., strategy='nonlinear_ocp')


def test_spatial_dynamics_close_speed_and_account_for_seam_braking():
    points = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
    w = np.array([4., 6., 8., 10.])
    ds, dt, acceleration, _, _ = segment_dynamics(points, np.zeros(4), w, .33)
    np.testing.assert_allclose(np.roll(w, -1), w+2*acceleration*ds)
    assert acceleration[-1] == -3.
    np.testing.assert_allclose(dt, 2/(np.sqrt(w)+np.sqrt(np.roll(w, -1))))


@pytest.mark.parametrize('clockwise,origin', [(True, (0., 0., 0.)), (False, (2., -3., .7))])
def test_nlp_generalizes_and_only_exports_a_densely_validated_improvement(clockwise, origin):
    grid, corridor = synthetic_corridor((3.2, 2.4), origin, clockwise)
    path, _, report = optimize_nonlinear_lap(
        grid, corridor, PlanningConfig(), limits(), np.zeros(48),
        max_iterations=2, max_seconds=25.)
    assert report['planner'] == 'periodic_spatial_nonlinear_optimal_control'
    assert validate_path(grid, path, PlanningConfig())['valid']
    assert report['estimated_lap_s'] <= report['nonlinear_warm_start_estimated_lap_s']
    assert report['estimated_lap_s'] == pytest.approx(timed_path(path, limits())[0])
    assert report['velocity_limits']['strategy'] == 'nonlinear_ocp'
    assert report['nonlinear_search']  # Actually exercise the joint NLP.


def test_nonfinite_or_infeasible_claimed_success_preserves_incumbent():
    grid, corridor = synthetic_corridor()
    def bad_result(fun, x0, **kwargs):
        return SimpleNamespace(x=np.full(len(x0), np.nan), success=True, message='bad', nfev=1)
    with patch('autodrive_roboracer.nonlinear_lap.minimize', side_effect=bad_result):
        path, _, report = optimize_nonlinear_lap(
            grid, corridor, PlanningConfig(), limits(), np.zeros(48), max_iterations=1)
    assert report['estimated_lap_s'] == report['nonlinear_warm_start_estimated_lap_s']
    assert validate_path(grid, path, PlanningConfig())['valid']


def test_budget_expiry_keeps_validated_incumbent():
    grid, corridor = synthetic_corridor()
    path, _, report = optimize_nonlinear_lap(
        grid, corridor, PlanningConfig(), limits(), np.zeros(48),
        max_iterations=1, max_seconds=1e-9)
    assert report['termination'] == 'time_budget_retained_best_validated_line'
    assert validate_path(grid, path, PlanningConfig())['valid']


def test_joint_nlp_can_improve_a_feasible_line_without_warm_start_help():
    grid, corridor = synthetic_corridor()
    config = PlanningConfig()
    baseline = timed_path(corridor.reference, limits())[0]
    report = dict(reference_knots=corridor.reference.knots.tolist(),
                  baseline_estimated_lap_s=baseline, estimated_lap_s=baseline,
                  validation=validate_path(grid, corridor.reference, config))
    with patch('autodrive_roboracer.nonlinear_lap.optimize_minimum_time',
               return_value=(corridor.reference, np.zeros(48), report)):
        path, _, result = optimize_nonlinear_lap(
            grid, corridor, config, limits(), np.zeros(48), max_iterations=30, max_seconds=30.)
    assert result['estimated_lap_s'] < baseline*.995
    assert any('collocation_lap_s' in event for event in result['nonlinear_search'])
    assert validate_path(grid, path, config)['valid']


def test_rolling_speed_and_projection_are_periodic_for_three_laps():
    _, corridor = synthetic_corridor((3.2, 2.4))
    route = RacingReference(corridor.reference, limits())
    phases = np.linspace(-.4, 3*route.length+.4, 600)
    previous = None
    for progress in phases:
        point, yaw, _, speed = route.at(progress)
        projected, error, _ = route.project(point, yaw, previous)
        if previous is not None:
            assert projected >= previous-.04
        previous = projected
        assert error < .04 and speed > .5
        assert speed == pytest.approx(float(route.at(progress+route.length)[3]))


def test_racing_pi_does_not_delay_corner_target_or_lift_off():
    config = SpeedConfig(target_speed=3., speed_ceiling=12., acceleration=2.,
                        coast_deceleration=1.5, lateral_acceleration=6.)
    loop = SpeedController(config, continuous=True, throttle_fall_rate=.12)
    loop.reference, loop.previous_throttle = 7., .4
    throttle, reference = loop.step(7., 0., 100., .05, envelope_target=True)
    assert reference <= 3.
    assert throttle < .4-.12*.05  # Braking need bypasses throttle fall smoothing.
    config.target_speed = 5.
    _, next_reference = loop.step(3., 0., 100., .05, envelope_target=True)
    assert next_reference <= 3.1+1e-9  # Acceleration still ramps.


def test_racing_pi_keeps_curvature_and_explicit_stop_gates():
    config = SpeedConfig(target_speed=8., speed_ceiling=12.)
    loop = SpeedController(config, continuous=True)
    loop.reference, loop.previous_throttle = 8., .3
    _, reference = loop.step(8., 1., 100., .05, envelope_target=True)
    assert reference < 1.
    assert loop.step(3., 0., .1, .05, envelope_target=True)[0] == 0.


def test_obstacle_coast_then_stale_pose_recovery_does_not_latch_zero_speed():
    _, corridor = synthetic_corridor()
    route = RacingReference(corridor.reference, limits())
    tracker = GeometricTracker(route, MPCConfig())
    point, yaw, curvature, profile = route.at(1.)
    state = np.r_[point+.165*np.array([np.cos(yaw), np.sin(yaw)]), yaw, 1.122, 0., 0., 0.]
    previous = np.array([0., 0.])  # Supervisor coast while car is still rolling.
    for generation in (1, 2, 3):
        target = rolling_recovery_reference(profile, previous[0], state[3])
        tracker.submit(state, previous, np.array([[*point, yaw, target, curvature]]), generation)
        previous = np.asarray(tracker.poll()['command'])
        assert previous[0] == pytest.approx(state[3])
        assert previous[0] <= profile
    # An overspeed estimate cannot request more than the safe envelope.
    assert rolling_recovery_reference(1., 0., 4.) == 1.
