"""Checking-stage messages contain actionable bounds and stop reasons."""
import json
import subprocess
import sys
import pytest
import numpy as np
from types import SimpleNamespace
from unittest.mock import patch

from autodrive_roboracer.planning_diagnostics import announce, checking, run_planner_logged
from autodrive_roboracer.track_geometry import PlanningConfig, validate_path
from test_track_planning import circle, ring
from test_lap_time_planning import synthetic_corridor
from autodrive_roboracer.lap_time_sqp import optimize_time_line
from autodrive_roboracer.minimum_curvature import path_from_offsets
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.steering_smoothing import smooth_steering_seed


def test_validation_reports_start_footprint_and_final_checks(capsys):
    result = validate_path(ring(), circle(), PlanningConfig(), debug_label='test route')
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert [line['event'] for line in lines] == ['started', 'footprint_checked', 'completed']
    assert lines[-1]['valid'] == result['valid']
    assert 'clearance_margin_m' in lines[-1]
    assert 'peak_curvature_per_m' in lines[-1]


def test_stage_reports_failure_instead_of_silence(capsys):
    with pytest.raises(ValueError):
        with checking('final route check'):
            raise ValueError('test rejection')
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert lines[-1]['event'] == 'failed'
    assert lines[-1]['reason'] == 'test rejection'


def test_nonfinite_solver_diagnostic_does_not_break_logging(capsys):
    announce('qp', 'completed', residual=float('inf'))
    assert json.loads(capsys.readouterr().out)['residual'] is None


def test_planner_output_is_forwarded_live_without_reading_shared_log(tmp_path):
    filename = tmp_path/'planning.log'
    release = tmp_path/'release'
    finished = tmp_path/'finished'
    lines = []

    def emit(line):
        lines.append(line)
        if line == 'checking started\n':
            assert not finished.exists(), 'progress arrived only after child finished'
            release.touch()

    script = ("import pathlib,sys,time\n"
              "print('checking started', flush=True)\n"
              "while not pathlib.Path(sys.argv[1]).exists(): time.sleep(.01)\n"
              "pathlib.Path(sys.argv[2]).touch()\n"
              "print('checking completed', flush=True)\n")
    with filename.open('x') as output, \
            patch('builtins.open', side_effect=OSError(61, 'No data available')) as read:
        run_planner_logged([sys.executable, '-u', '-c', script, str(release), str(finished)],
                           output, timeout=5., emit=emit)
    read.assert_not_called()
    assert ''.join(lines) == filename.read_text() == 'checking started\nchecking completed\n'
    assert finished.exists()


def test_streaming_kills_timed_out_planner_and_drains_its_output(tmp_path, capsys):
    filename = tmp_path/'planning.log'
    children = []
    spawn = subprocess.Popen

    def remember(*args, **kwargs):
        child = spawn(*args, **kwargs)
        children.append(child)
        return child

    with filename.open('x') as output, \
            patch('autodrive_roboracer.planning_diagnostics.subprocess.Popen', side_effect=remember):
        with pytest.raises(subprocess.TimeoutExpired):
            run_planner_logged([sys.executable, '-u', '-c',
                                "import time; print('checking started'); time.sleep(60)"], output, timeout=1.)
    assert children[0].poll() is not None
    assert capsys.readouterr().out == filename.read_text() == 'checking started\n'


def test_streaming_preserves_partial_final_line_and_child_failure(tmp_path, capsys):
    filename = tmp_path/'planning.log'
    with filename.open('x') as output:
        with pytest.raises(subprocess.CalledProcessError) as failure:
            run_planner_logged([sys.executable, '-u', '-c',
                                "import sys; sys.stderr.write('final checking failure'); sys.exit(3)"],
                               output, timeout=3.)
    assert failure.value.returncode == 3
    assert capsys.readouterr().out == filename.read_text() == 'final checking failure'


@pytest.mark.parametrize('sprint', [False, True])
def test_lap_time_modes_log_three_retries_and_keep_safe_source(sprint, capsys):
    grid, corridor = synthetic_corridor()
    source = np.zeros(48)
    path = path_from_offsets(corridor, source)
    solver = SimpleNamespace(setup=lambda **kw: None, solve=lambda **kw: SimpleNamespace(
        x=np.full(176, 1000.), info=SimpleNamespace(status_val=8, status='run time limit reached')))
    with patch('autodrive_roboracer.lap_time_sqp.osqp.OSQP', return_value=solver), \
            patch('autodrive_roboracer.lap_time_sqp.smooth_steering_seed', return_value=(source, [])), \
            patch('autodrive_roboracer.lap_time_sqp.optimize_parameterization',
                  return_value=(path, source, corridor, [])):
        result, offsets, report = optimize_time_line(
            grid, corridor, PlanningConfig(), SpeedLimits(), source,
            max_iterations=5, straight_sprint=sprint)
    logs = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    retries = [line for line in logs if line['event'] == 'rebuilding_qp']
    assert [line['retry'] for line in retries] == [1, 2, 3]
    assert [line['trust_region_m'] for line in retries] == [.04, .02, .01]
    assert any(line['event'] == 'rejected' and line.get('reasons') == ['offset bounds'] for line in logs)
    assert any(line['stage'] == 'lap_time_qp' and line.get('limited') for line in logs)
    assert any(line['stage'] == 'lap_time_seed' and '3 QP retries' in line.get('reason', '') for line in logs)
    assert report['fallback_used']
    assert validate_path(grid, result, PlanningConfig())['valid']
    np.testing.assert_array_equal(offsets, source)


def test_smoothing_retries_are_logged_and_cannot_replace_source(capsys):
    grid, corridor = synthetic_corridor()
    source = np.zeros(48)
    solver = SimpleNamespace(setup=lambda **kw: None, solve=lambda **kw: SimpleNamespace(
        x=np.full(48, 1000.), info=SimpleNamespace(status_val=1)))
    with patch('autodrive_roboracer.steering_smoothing.osqp.OSQP', return_value=solver) as factory:
        offsets, history = smooth_steering_seed(
            grid, corridor, PlanningConfig(), SpeedLimits(), source, iterations=10)
    logs = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert factory.call_count == 4
    assert [line['retry'] for line in logs if line['event'] == 'rebuilding_qp'] == [1, 2, 3]
    assert logs[-1]['reason'] == 'no validated descent after 3 QP retries'
    assert history == []
    np.testing.assert_array_equal(offsets, source)
