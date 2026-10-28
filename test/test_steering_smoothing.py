"""Time-driven smoothing across arbitrary track frames, without changing grip limits."""

from types import SimpleNamespace
from dataclasses import replace
from unittest.mock import patch

import numpy as np
import pytest

from autodrive_roboracer.lap_time_sqp import timed_path
from autodrive_roboracer.minimum_curvature import path_from_offsets
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.steering_smoothing import smooth_steering_seed, optimize_parameterization
from autodrive_roboracer.track_geometry import PeriodicPath, PlanningConfig, validate_path
from test_lap_time_planning import synthetic_corridor


@pytest.mark.parametrize('power', [2., 4.])
def test_wavy_steering_is_removed_only_when_the_validated_speed_envelope_improves(power):
    limits = SpeedLimits(maximum=6., friction=1., grip_fraction=.95,
                         lateral_acceleration=8.5, acceleration=1.5, deceleration=1.5,
                         steering_rate=1.)
    for origin, clockwise in (((0., 0., 0.), True), ((2., -3., .7), False)):
        grid, corridor = synthetic_corridor(origin=origin, clockwise=clockwise)
        initial = .02*np.sin(np.arange(48)*2*np.pi*12/48)
        before = timed_path(path_from_offsets(corridor, initial), limits)[0]
        offsets, history = smooth_steering_seed(
            grid, corridor, PlanningConfig(), limits, initial, iterations=4, power=power)
        line = path_from_offsets(corridor, offsets)
        assert validate_path(grid, line, PlanningConfig())['valid']
        assert timed_path(line, limits)[0] < .99*before
        assert history and all(h['after_s'] < h['before_s'] for h in history)
        np.testing.assert_allclose(initial, .02*np.sin(np.arange(48)*2*np.pi*12/48))


def test_bad_solver_proposal_cannot_replace_the_validated_source():
    grid, corridor = synthetic_corridor()
    source = np.zeros(48)
    for proposal in (np.full(48, 1000.), np.full(48, float('nan')), None):
        solver = SimpleNamespace(setup=lambda **kw: None, solve=lambda **kw:
                                 SimpleNamespace(x=proposal, info=SimpleNamespace(status_val=1)))
        with patch('autodrive_roboracer.steering_smoothing.osqp.OSQP', return_value=solver):
            offsets, history = smooth_steering_seed(
                grid, corridor, PlanningConfig(), SpeedLimits(), source, iterations=1)
        np.testing.assert_array_equal(offsets, source)
        assert history == []


def test_knot_redistribution_removes_rate_artifacts_without_moving_waypoints():
    limits = SpeedLimits(maximum=6., friction=1., grip_fraction=.95,
                         lateral_acceleration=8.5, acceleration=1.5, deceleration=1.5,
                         steering_rate=1.)
    for origin, clockwise in (((0., 0., 0.), True), ((2., -3., .7), False)):
        grid, corridor = synthetic_corridor(origin=origin, clockwise=clockwise)
        increments = 1.+.25*np.sin(np.arange(48)*2*np.pi*8/48)
        knots = np.r_[0., np.cumsum(increments)]
        knots *= corridor.reference.period/knots[-1]
        corridor = replace(corridor, reference=PeriodicPath(corridor.reference.points, knots))
        source = path_from_offsets(corridor, np.zeros(48))
        before = timed_path(source, limits)[0]
        line, offsets, output, history = optimize_parameterization(
            grid, corridor, PlanningConfig(), limits, np.zeros(48), cycles=1,
            smoothing_iterations=0)
        assert validate_path(grid, line, PlanningConfig())['valid']
        assert timed_path(line, limits)[0] < .95*before
        np.testing.assert_array_equal(line.points, source.points)
        np.testing.assert_array_equal(corridor.reference.knots, knots)
        np.testing.assert_allclose(path_from_offsets(output, offsets).knots, line.knots)
        assert history
