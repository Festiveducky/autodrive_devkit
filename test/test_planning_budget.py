"""Budget exhaustion retains validated geometry instead of killing planning."""
import time
from unittest.mock import patch

import numpy as np
import pytest

from autodrive_roboracer.lap_time_sqp import optimize_time_line
from autodrive_roboracer.planning_budget import solver_budget
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.steering_smoothing import optimize_parameterization, smooth_steering_seed
from autodrive_roboracer.track_geometry import PlanningConfig, validate_path
from test_lap_time_planning import synthetic_corridor


def test_expired_search_returns_validated_baseline_without_solver_or_parameterization():
    grid, corridor = synthetic_corridor()
    with patch('autodrive_roboracer.lap_time_sqp.osqp.OSQP') as solver, \
            patch('autodrive_roboracer.lap_time_sqp.optimize_parameterization') as parameterize:
        path, offsets, report = optimize_time_line(
            grid, corridor, PlanningConfig(), SpeedLimits(), np.zeros(48),
            max_seconds=1e-9, max_iterations=60)
    solver.assert_not_called()
    parameterize.assert_not_called()
    assert report['termination'] == 'time_budget_retained_best_validated_line'
    assert report['fallback_used']
    assert validate_path(grid, path, PlanningConfig())['valid']
    np.testing.assert_array_equal(offsets, np.zeros(48))


def test_expired_budget_cannot_export_a_baseline_violating_tracking_limits():
    grid, corridor = synthetic_corridor()
    with pytest.raises(ValueError, match='tracking angle/rate'):
        optimize_time_line(grid, corridor, PlanningConfig(), SpeedLimits(), np.zeros(48),
                           steering_limit=.02, max_seconds=1e-9)


def test_smoothing_and_knot_search_share_deadline_without_launching_qps():
    grid, corridor = synthetic_corridor()
    alpha = np.zeros(48)
    with patch('autodrive_roboracer.steering_smoothing.osqp.OSQP') as solver:
        result, steps = smooth_steering_seed(grid, corridor, PlanningConfig(), SpeedLimits(),
                                            alpha, deadline=time.monotonic()-1.)
        path, offsets, output_corridor, history = optimize_parameterization(
            grid, corridor, PlanningConfig(), SpeedLimits(), alpha, deadline=time.monotonic()-1.)
    solver.assert_not_called()
    assert steps == [] and history == []
    np.testing.assert_array_equal(alpha, result)
    np.testing.assert_array_equal(alpha, offsets)
    np.testing.assert_array_equal(path.knots, output_corridor.reference.knots)


def test_each_solver_call_is_bounded_by_remaining_budget_and_five_seconds():
    assert solver_budget(None) == {}
    assert 0 < solver_budget(time.monotonic()+.02)['time_limit'] <= .02
    assert solver_budget(time.monotonic()+100.)['time_limit'] == 5.


@pytest.mark.parametrize('seconds', [0., -1., float('inf'), float('nan')])
def test_invalid_budget_is_rejected(seconds):
    grid, corridor = synthetic_corridor()
    with pytest.raises(ValueError, match='budget'):
        optimize_time_line(grid, corridor, PlanningConfig(), SpeedLimits(), np.zeros(48),
                           max_seconds=seconds)


def test_timeout_and_progress_options_reach_ros_session():
    from autodrive_roboracer.racing_manager import command
    args = command('map', 'track_2', 3, '', '/tmp/output', mapping_timeout=450.,
                   planning_timeout=600., search_seconds=400., progress_interval=3.)
    for expected in ('mapping_timeout:=450.0', 'planning_timeout:=600.0',
                     'planning_search_seconds:=400.0', 'planning_progress_interval:=3.0'):
        assert expected in args
