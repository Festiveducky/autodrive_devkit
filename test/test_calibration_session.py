"""Recording and transport supervision with mocks; never launch driving nodes."""
import io
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from autodrive_roboracer.acceleration_calibration import AccelerationCalibration
from autodrive_roboracer.calibration_session import CalibrationSession, trial_summary


def test_receipt_and_acquisition_freshness_and_exclusive_owner_are_required():
    keys = ('motion_speed', 'clearance', 'yaw_rate', 'steering', 'throttle', 'lap', 'gate')
    node = SimpleNamespace(receipts={k: 10. for k in keys},
        latest={k: 0. for k in keys}, stamps={k: 5. for k in keys})
    node.latest['gate'] = True
    assert CalibrationSession.inputs_healthy(node, 10.1, 5.1)
    node.latest['gate'] = False
    assert not CalibrationSession.inputs_healthy(node, 10.1, 5.1)
    node.latest['gate'] = True
    node.stamps['motion_speed'] = 4.
    assert not CalibrationSession.inputs_healthy(node, 10.1, 5.1)
    node.stamps['motion_speed'] = 5.
    node.receipts['clearance'] = 9.
    assert not CalibrationSession.inputs_healthy(node, 10.1, 5.1)


def test_tick_records_and_limits_with_no_use_of_evaluation_speed_for_control():
    p = AccelerationCalibration()
    for i in range(42):
        p.step(i*.05, 0., 10., .6, 0., 0., 0, 0)
    node = SimpleNamespace(policy=p, latest=dict(wheel_speed=1., evaluation_speed=1000.,
        throttle=.1, steering=0., yaw_rate=0., clearance=(10., .6), lap=(0, 0)),
        receipts={'wheel_speed': 100.}, stamps={'wheel_speed': 2.1},
        samples=[], csv=None, csv_file=io.StringIO(),
        started=99., last_tick_wall=None, last_print=None, last_phase=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2100000000)),
        input_problem=lambda now, physics: None, publish=Mock())
    with patch('autodrive_roboracer.calibration_session.time.monotonic', return_value=100.):
        CalibrationSession.tick(node)
    assert p.phase == 'accelerating' and p.peak_speed == 1.
    assert 0. < node.publish.call_args.args[0] <= .25
    assert node.samples[0]['evaluation_speed_m_s'] == 1000.
    assert 'simulation_stamp_s' in node.csv_file.getvalue()
    # A fresh independent scan speed can cut propulsion before wheels catch up.
    node.latest['lidar_speed'] = 3.2
    node.stamps['lidar_speed'] = 2.1
    node.receipts['lidar_speed'] = 100.
    node.last_tick_wall = None
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2150000000))
    with patch('autodrive_roboracer.calibration_session.time.monotonic', return_value=100.1):
        CalibrationSession.tick(node)
    assert p.phase == 'coasting' and node.publish.call_args.args[0] == 0.


def test_summary_excludes_powered_feedback_and_never_adopts_new_limits():
    p = AccelerationCalibration()
    p.phase, p.reason = 'completed', 'test'
    rows = []
    for i in range(20):
        t = i*.05
        rows.append(dict(phase='coasting', applied_throttle=.2 if i < 2 else 0.,
            yaw_rate_rad_s=0., wheel_stamp_s=t, wheel_speed_m_s=3.-2*t,
            lidar_stamp_s=t, lidar_speed_m_s=3.-2*t,
            evaluation_stamp_s=t, evaluation_speed_m_s=3.-2*t))
    result = trial_summary(rows, p)
    assert result['coast_estimates']['wheel']['median_deceleration_m_s2'] == pytest.approx(2.)
    assert result['coast_estimates']['wheel']['unique_samples'] == 18
    assert result['coast_estimates']['wheel']['usable_for_review']
    assert not result['limits_automatically_changed']
    p.phase = 'aborted'
    assert not trial_summary(rows, p)['coast_estimates']['wheel']['usable_for_review']


def test_rejected_raw_wheel_stream_does_not_abort_a_fresh_corrected_coast():
    keys = ('motion_speed', 'clearance', 'yaw_rate', 'steering', 'throttle', 'lap', 'gate')
    node = SimpleNamespace(receipts={k: 10. for k in keys},
        latest={k: 0. for k in keys}, stamps={k: 130.4 for k in keys})
    node.latest.update(gate=True, wheel_speed=1.88, motion_speed=2.65)
    node.receipts['wheel_speed'], node.stamps['wheel_speed'] = 9.5, 130.16
    assert CalibrationSession.input_problem(node, 10.1, 130.43) is None
    node.stamps['motion_speed'] = 130.
    assert 'motion_speed timestamp' in CalibrationSession.input_problem(node, 10.1, 130.43)


def test_missing_clock_reports_the_actual_recorded_startup_failure():
    node = SimpleNamespace(receipts={}, latest={}, stamps={})
    assert CalibrationSession.input_problem(node, 10., 0.) == 'waiting for simulator clock from bridge'
    assert not CalibrationSession.inputs_healthy(node, 10., 0.)


def test_bridge_configuration_publishes_the_clock_before_motion_is_allowed():
    calls = []
    def start(*args, **kwargs):
        calls.append((args, kwargs))
        if args[0] == 'frontend':
            raise RuntimeError('synthetic stop before spinning or publishing')
    node = SimpleNamespace(get_node_names=lambda: [], start=start, root=__import__('pathlib').Path('/tmp/test'))
    with pytest.raises(RuntimeError, match='synthetic stop'):
        CalibrationSession.run(node)
    parameters = calls[0][1]['parameters']
    assert parameters['use_simulator_clock'] is True
    assert parameters['command_owner'] == '/acceleration_calibration'
    assert calls[1][1]['parameters']['use_sim_time'] is True
