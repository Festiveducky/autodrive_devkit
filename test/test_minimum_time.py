"""Generalized minimum-time search and independent export gates."""

from dataclasses import replace
import json
from unittest.mock import patch

import numpy as np
import pytest

from autodrive_roboracer.minimum_time import optimize_minimum_time, periodic_basis
from autodrive_roboracer.corner_exit import corner_exit_seeds
from autodrive_roboracer.lap_time_sqp import timed_path
from autodrive_roboracer.racing_manager import command
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.track_geometry import PlanningConfig, validate_path
from test_lap_time_planning import synthetic_corridor


def limits():
    return SpeedLimits(maximum=6., friction=1., grip_fraction=.95,
                       lateral_acceleration=6., acceleration=2., deceleration=1.5,
                       steering_rate=1., strategy='minimum_time')


def test_periodic_reduced_basis_has_no_start_line_discontinuity():
    b = periodic_basis(np.array([0., .12, .5, 1.]), 12)
    np.testing.assert_allclose(b[0], b[-1], atol=1e-12)
    np.testing.assert_allclose(b.sum(axis=1), 1., atol=1e-12)


def test_exit_proposals_are_frame_invariant_and_bound_offsets():
    outputs = []
    for origin in ((0., 0., 0.), (2., -3., .7)):
        _, corridor = synthetic_corridor((3.2, 1.5), origin)
        alpha = .2*np.sin(np.arange(48)*2*np.pi/48)
        outputs.append(corner_exit_seeds(corridor, alpha, np.full(48, -.35), np.full(48, .35)))
    assert len(outputs[0]) >= 3
    for (label, first), (second_label, second) in zip(*outputs):
        assert label == second_label
        np.testing.assert_allclose(first, second, atol=1e-10)
        assert max(abs(first)) <= .35


@pytest.mark.parametrize('clockwise,origin', [(True, (0., 0., 0.)), (False, (2., -3., .7))])
def test_search_generalizes_frame_direction_and_preserves_limits(clockwise, origin):
    grid, corridor = synthetic_corridor((3.2, 2.4), origin, clockwise)
    path, offsets, report = optimize_minimum_time(
        grid, corridor, PlanningConfig(), limits(), np.zeros(48), max_iterations=1)
    assert validate_path(grid, path, PlanningConfig())['valid']
    assert report['planner'] == 'multistart_direct_minimum_time'
    assert report['estimated_lap_s'] <= report['warm_start_estimated_lap_s']
    assert report['estimated_lap_s'] == pytest.approx(timed_path(path, limits())[0])
    assert report['velocity_limits']['lateral_acceleration'] == 6.
    assert report['target_reached_in_model'] == (report['estimated_lap_s'] <= 6.5)
    assert np.isfinite(offsets).all()


@pytest.mark.parametrize('bad_value', [1000., np.nan])
def test_infeasible_optimizer_output_cannot_replace_validated_incumbent(bad_value, capsys):
    grid, corridor = synthetic_corridor()
    def bad_result(fun, x0, **kwargs):
        from types import SimpleNamespace
        return SimpleNamespace(x=np.full(len(x0), bad_value), success=True,
                               message='claimed solved', nfev=1)
    with patch('autodrive_roboracer.minimum_time.minimize', side_effect=bad_result):
        path, _, report = optimize_minimum_time(
            grid, corridor, PlanningConfig(), limits(), np.zeros(48), max_iterations=1)
    assert validate_path(grid, path, PlanningConfig())['valid']
    assert report['estimated_lap_s'] <= report['warm_start_estimated_lap_s']
    logs = [json.loads(line) for line in capsys.readouterr().out.splitlines() if line.startswith('{')]
    assert sum(line.get('stage') == 'direct_search' and line['event'] == 'started' for line in logs) >= 3
    assert any(line.get('stage') == 'direct_candidate' and line['event'] == 'rejected' for line in logs)
    assert any(line.get('stage') == 'direct_search' and line['event'] == 'completed'
               and line['reason'] == 'claimed solved' for line in logs)
    assert logs[-1]['stage'] == 'minimum_time_search' and logs[-1]['event'] == 'completed'


def test_budget_keeps_safe_best_and_target_does_not_inflate_vehicle_limits():
    grid, corridor = synthetic_corridor()
    path, _, report = optimize_minimum_time(
        grid, corridor, PlanningConfig(), limits(), np.zeros(48), max_iterations=1,
        max_seconds=1e-9, target_lap_s=.01)
    assert report['termination'] == 'time_budget_retained_best_validated_line'
    assert not report['target_reached_in_model']
    assert report['velocity_limits']['maximum'] == 6.
    assert validate_path(grid, path, PlanningConfig())['valid']


def test_third_selection_reaches_session_and_velocity_envelope():
    assert 'path_generator:=minimum_time' in command('map', 'arbitrary_track', 3, '', '/tmp/test',
                                                    'minimum_time')
    assert replace(limits(), strategy='minimum_time').strategy == 'minimum_time'
