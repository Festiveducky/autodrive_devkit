"""Exercise orchestration without launching actuators or relying on Unity."""

import importlib.util
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

pytestmark = pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')


def test_frontend_receives_observer_option_and_physical_measurement_speed_limit():
    from pathlib import Path
    from autodrive_roboracer.race_session_node import RaceSession
    calls = []
    node = SimpleNamespace(root=Path('/tmp/test'), share=Path(__file__).resolve().parents[1],
        options=dict(calibration_file='unused', generated_directory='/tmp/generated'), imu_speed_observer=True,
        start=lambda *a, **kw: calls.append((a, kw)))
    RaceSession.start_inputs(node, .059, dict(use_sim_time=True))
    frontend = next(kw['parameters'] for a, kw in calls if a[0] == 'frontend')
    assert frontend['use_imu_speed_observer'] is True
    assert frontend['max_speed'] == 12.
    ekf_args, _ = next(call for call in calls if call[0][0] == 'ekf')
    assert ekf_args[4] is None
    assert ekf_args[5]['twist0'] == '/local_odometry/longitudinal_twist'
    assert 'odom0' not in ekf_args[5]


def session(directory):
    from autodrive_roboracer.race_session_node import RaceSession
    fake = MagicMock()
    fake.imu_speed_observer = False
    fake.root = directory
    fake.share = directory
    calibration = directory/'encoder.json'
    calibration.write_text('{}')
    config = directory/'racing.yaml'
    config.write_text('{}')
    fake.options = dict(calibration_file=str(calibration), racing_config=str(config),
                        initial_pace=2., maximum_pace=2.5, mapping_speed=1.5,
                        mapping_timeout=30., planning_timeout=30., race_laps=2,
                        path_generator='original')
    fake.get_node_names.return_value = []
    fake.values = {'collisions': 0, 'mapping': {'save_status': 'saved draft: /tmp/fresh_map'},
                   'mapping_control': dict(throttle=0., speed_m_s=0., healthy=True),
                   'lap_state': dict(stamp_s=10., epoch=0, lap_count=5),
                   'filtered_odometry': {'pose': [0., 0., 0.]}}
    fake.receipts = {}
    fake.best_lap.observe.return_value = None
    fake.speed = 0.
    fake.mapping_stopped.side_effect = lambda: RaceSession.mapping_stopped(fake)
    fake.prepare_mapping_stop.side_effect = lambda: fake.call('/mapping_controller/finish', None, None)
    fake.pose.return_value = [3., -2., .7]
    fake.children = {}
    order = []

    def start(key, package, executable, node, *args, **kwargs):
        assert key not in fake.children
        fake.children[key] = executable
        order.append(('start', key, executable, kwargs))

    def stop(key):
        del fake.children[key]
        order.append(('stop', key))

    def pump():
        progress = 10*fake.pump.call_count
        fake.values['control'] = dict(
            stamp_s=progress, progress_m=progress, route_length_m=10., healthy=True,
            localization_recovery=False, tracking_error_m=.02, pose_uncertainty_radius_m=0.)

    fake.start.side_effect, fake.stop.side_effect = start, stop
    fake.pump.side_effect = pump
    fake.call.return_value = SimpleNamespace(results=[SimpleNamespace(successful=True)])
    return RaceSession, fake, order


@pytest.mark.parametrize('generator', ['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def test_generated_run_uses_saved_pose_and_exact_profile_without_mapping_or_planning(tmp_path, generator):
    cls, fake, order = session(tmp_path)
    fake.options.update(preset_library=str(tmp_path/'saved_profiles'), generated_directory='/tmp/generated',
                        track_id='track_2')
    fake.values['control'] = dict(input_ready=True, unrestricted_profile_peak_m_s=3.)
    record = dict(directory='/tmp/generated', map_id='example', generator=generator,
                  initial_pose=[1., 2., .3], maximum_speed=5., meters_per_encoder_unit=.059)
    with patch('autodrive_roboracer.generated_replay.load_generated', return_value=record), \
            patch('autodrive_roboracer.generated_replay.snapshot_generated',
                  return_value=dict(map_file=str(tmp_path/'mapping/map.yaml'))), \
            patch('autodrive_roboracer.race_session_node.generate') as geometry, \
            patch('autodrive_roboracer.race_session_node.run_planner_logged') as planner:
        cls.run(fake)
    geometry.assert_not_called()
    planner.assert_not_called()
    executables = [row[2] for row in order if row[0] == 'start']
    assert 'async_slam_toolbox_node' not in executables
    assert 'mapping_controller_node' not in executables
    assert executables.count('nmpc_tracker_node') == 1
    localizer = next(row for row in order if row[:2] == ('start', 'localizer'))
    assert localizer[3]['parameters']['initial_pose'] == [1., 2., .3]
    # Preserve the generated speed envelope's original 5 m/s ceiling, even if
    # its actual curvature-limited peak is only 3 m/s.
    pace_requests = [call.args[2] for call in fake.call.call_args_list
                     if call.args[0] == '/race_driver/set_parameters']
    assert pace_requests[0].parameters[0].value.double_value == 5.
    assert fake.collision_start == 0
    assert fake.record.call_args.args[0] == 'finished'


def test_continuous_generated_stop_disarms_before_a_clean_finish(tmp_path):
    cls, fake, _ = session(tmp_path)
    fake.options.update(preset_library=str(tmp_path/'saved_profiles'), generated_directory='/tmp/generated',
                        track_id='track_2', race_laps=0)
    fake.phase = 'racing'
    record = dict(directory='/tmp/generated', map_id='example', generator='original',
                  initial_pose=[0., 0., 0.], maximum_speed=5., meters_per_encoder_unit=.059)
    with patch('autodrive_roboracer.generated_replay.load_generated', return_value=record), \
            patch('autodrive_roboracer.generated_replay.snapshot_generated',
                  return_value=dict(map_file=str(tmp_path/'mapping/map.yaml'))), \
            patch.object(cls, 'race_route', side_effect=KeyboardInterrupt):
        cls.run(fake)
    fake.enable.assert_called_with('/nmpc', False)
    fake.wait.assert_called_once()
    assert fake.record.call_args.args[0] == 'finished'
    assert fake.record.call_args.kwargs['user_stopped']


@pytest.mark.parametrize('generator', ['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def test_one_run_handoff_preserves_bridge_odometry_and_stopped_pose(tmp_path, generator):
    cls, fake, order = session(tmp_path)
    fake.options['path_generator'] = generator
    loop = SimpleNamespace(distance=25., clockwise=False, points=[[0., 0., 0.]],
                           observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate') as generate, \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged') as optimize:
        cls.run(fake)
    assert sum(x[:2] == ('start', 'bridge') for x in order) == 1
    assert sum(x[:2] == ('start', 'frontend') for x in order) == 1
    assert sum(x[:2] == ('start', 'ekf') for x in order) == 1
    mapping_stop = order.index(('stop', 'driver'))
    racing_start = next(i for i, x in enumerate(order) if x[:3] == (
        'start', 'driver', 'nmpc_tracker_node'))
    assert mapping_stop < racing_start
    racing_call = next(c for c in fake.start.call_args_list if c.args[2] == 'nmpc_tracker_node')
    assert racing_call.args[5]['pace'] == .5
    phases = [c.args[0] for c in fake.record.call_args_list]
    assert phases.index('acquiring_path') < phases.index('racing')
    localizer = next(x for x in order if x[:2] == ('start', 'localizer'))
    assert order.index(('stop', 'slam')) < order.index(localizer)
    assert localizer[3]['parameters']['initial_pose'] == [3., -2., .7]
    assert generate.call_args.kwargs['clockwise'] is False
    assert generate.call_args.kwargs['start'] == [3., -2.]
    assert optimize.call_count == 1
    cmd = optimize.call_args.args[0]
    assert cmd[cmd.index('--generator')+1] == generator
    assert float(cmd[cmd.index('--search-seconds')+1]) < fake.options['planning_timeout']
    assert not any('/reset' in str(c) for c in fake.call.call_args_list)
    assert ('/nmpc', True) in [c.args for c in fake.enable.call_args_list]


def test_invalid_map_never_starts_a_racing_driver(tmp_path):
    cls, fake, order = session(tmp_path)
    loop = SimpleNamespace(distance=25., clockwise=True, points=[], observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate',
                  side_effect=ValueError('incomplete corridor')):
        with pytest.raises(ValueError, match='incomplete corridor'):
            cls.run(fake)
    assert ('stop', 'driver') in order
    assert not any(x[:3] == ('start', 'driver', 'nmpc_tracker_node') for x in order)
    assert ('/nmpc', True) not in [c.args for c in fake.enable.call_args_list]


def test_acquisition_pace_steps_pass_the_real_rolling_tracker_guard(tmp_path):
    from rclpy.parameter import Parameter
    from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
    from autodrive_roboracer.racing_reference import SpeedLimits

    cls, fake, _ = session(tmp_path)
    tracker = MagicMock()
    tracker.config.maximum_speed = 5.5
    tracker.enabled, tracker.recovering, tracker.pace = True, False, .5
    tracker.input_health.return_value = None
    tracker.route.limits = SpeedLimits(maximum=.5)
    requested = []

    def call(service, kind, request):
        if service != '/race_driver/set_parameters':
            return SimpleNamespace(success=True)
        parameters = [Parameter.from_parameter_msg(p) for p in request.parameters]
        result = NMPCTrackerNode.update_pace(tracker, parameters)
        assert result.successful, result.reason
        requested.append(tracker.pace)
        return SimpleNamespace(results=[result])

    fake.call.side_effect = call
    loop = SimpleNamespace(distance=25., clockwise=False, points=[], observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged'):
        cls.run(fake)
    assert requested[:3] == [1., 1.5, 2.]
    acquisition = [c.kwargs['pace'] for c in fake.record.call_args_list
                   if c.args[0] == 'acquiring_path']
    assert acquisition == [.5, 1., 1.5, 2.]


def test_explicit_vehicle_conversion_does_not_also_restore_an_old_calibration(tmp_path):
    cls, fake, order = session(tmp_path)
    fake.options['meters_per_encoder_unit'] = .059
    fake.options['calibration_file'] = '/missing/ignored_old_calibration.json'
    loop = SimpleNamespace(distance=25., clockwise=False, points=[], observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged'):
        cls.run(fake)
    frontend = next(x for x in order if x[:2] == ('start', 'frontend'))
    assert frontend[3]['parameters']['meters_per_encoder_unit'] == .059
    assert frontend[3]['parameters']['encoder_calibration_file'] == ''
    assert frontend[3]['parameters']['refine_encoder_scale'] is False


@pytest.mark.parametrize('conversion', [float('nan'), -.1, 1.])
def test_invalid_vehicle_conversion_is_rejected_before_startup(tmp_path, conversion):
    cls, fake, order = session(tmp_path)
    fake.options['meters_per_encoder_unit'] = conversion
    with pytest.raises(ValueError, match='meters_per_encoder_unit'):
        cls.run(fake)
    assert order == []


def test_lap_return_cuts_throttle_and_plans_despite_low_stationary_clearance(tmp_path):
    cls, fake, order = session(tmp_path)
    fake.values['mapping']['tracking_valid'] = True
    observe = MagicMock(side_effect=[False, True, False])
    loop = SimpleNamespace(distance=25., clockwise=False, points=[], observe=observe)
    fake.handoff_ready.return_value = False
    fake.speed = 0.

    def call(service, *args):
        if service == '/mapping_controller/finish':
            order.append(('throttle cut',))
        return SimpleNamespace(results=[SimpleNamespace(successful=True)])

    fake.call.side_effect = call

    def wait(predicate, *args):
        if getattr(predicate, '__name__', '') == 'returned':
            assert predicate()
            assert fake.handoff_ready.call_count == 0
        elif len(args) > 1 and args[1].startswith('car did not stop with zero throttle'):
            assert ('throttle cut',) in order
            fake.speed = .3
            assert not predicate()
            fake.speed = 0.
            assert predicate()
            order.append(('stationary zero throttle accepted',))

    fake.wait.side_effect = wait
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged'):
        cls.run(fake)
    assert fake.handoff_ready.call_count == 1  # Diagnostic only, after standstill.
    assert order.index(('throttle cut',)) < order.index(('stationary zero throttle accepted',))
    assert order.index(('stationary zero throttle accepted',)) < order.index(('stop', 'driver'))


def test_first_new_lap_ends_mapping_even_when_odometry_return_never_matches(tmp_path):
    cls, fake, _ = session(tmp_path)
    loop = SimpleNamespace(distance=35., clockwise=False, points=[], observe=lambda p: False)

    def wait(predicate, *args):
        if getattr(predicate, '__name__', '') == 'returned':
            assert not predicate()  # Existing count 5 is inherited, not a new lap.
            fake.values['lap_state'] = dict(stamp_s=20., epoch=0, lap_count=6)
            assert predicate()
            assert fake.handoff_ready.call_count == 0

    fake.wait.side_effect = wait
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix', return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged'):
        cls.run(fake)
    assert any(c.args[0] == '/mapping_controller/finish' for c in fake.call.call_args_list)
    event = next(c for c in fake.record.call_args_list if c.args[0] == 'mapping_complete_waiting_for_coast')
    assert event.kwargs['completion_source'] == 'lap_crossing'


def test_refuses_an_existing_stack_before_spawning(tmp_path):
    cls, fake, order = session(tmp_path)
    fake.get_node_names.return_value = ['autodrive_bridge']
    with pytest.raises(RuntimeError, match='existing stack'):
        cls.run(fake)
    assert order == []


def test_positioning_waits_for_clear_stop_then_cuts_throttle(tmp_path):
    import time
    cls, fake, _ = session(tmp_path)
    fake.speed = .35
    fake.map_receipt = time.monotonic()
    fake.handoff_ready.side_effect = [False, True]

    def wait(predicate, *args):
        assert not predicate()
        assert not any(c.args[0] == '/mapping_controller/finish' for c in fake.call.call_args_list)
        assert predicate()

    fake.wait.side_effect = wait
    with patch('autodrive_roboracer.race_session_node.parking_steering', return_value=dict(steering=.5)):
        cls.prepare_mapping_stop(fake)
    assert [c.args[0] for c in fake.call.call_args_list] == [
        '/mapping_controller/prepare_handoff', '/mapping_controller/finish']
    assert fake.handoff_steering_pub.publish.call_count == 2


def test_failed_positioning_always_cuts_throttle_without_racing(tmp_path):
    cls, fake, _ = session(tmp_path)
    fake.wait.side_effect = RuntimeError('no clear stopping position within handoff limits')
    with pytest.raises(RuntimeError, match='no clear stopping position'):
        cls.prepare_mapping_stop(fake)
    assert fake.call.call_args.args[0] == '/mapping_controller/finish'
    assert not any(c.args == ('/nmpc', True) for c in fake.enable.call_args_list)


def test_full_mode_configures_full_profile_while_disabled_without_a_lap_ramp(tmp_path):
    from rclpy.parameter import Parameter
    from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
    from autodrive_roboracer.racing_reference import SpeedLimits

    cls, fake, _ = session(tmp_path)
    fake.options.update(pace_mode='full', maximum_pace=12.)
    fake.values['control'] = {'unrestricted_profile_peak_m_s': 6.1}
    tracker = MagicMock()
    tracker.enabled, tracker.pace = False, .5
    tracker.config.maximum_speed = 12.
    tracker.route.limits = SpeedLimits(maximum=.5)
    requests = []

    def call(service, kind, request):
        if service != '/race_driver/set_parameters':
            return SimpleNamespace(success=True)
        assert not tracker.enabled
        result = NMPCTrackerNode.update_pace(
            tracker, [Parameter.from_parameter_msg(p) for p in request.parameters])
        assert result.successful, result.reason
        requests.append(tracker.pace)
        return SimpleNamespace(results=[result])

    def enable(service, enabled):
        if service == '/nmpc':
            tracker.enabled = enabled

    fake.call.side_effect, fake.enable.side_effect = call, enable
    loop = SimpleNamespace(distance=25., clockwise=False, points=[], observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.run_planner_logged'):
        cls.run(fake)
    assert requests == [6.1]
    assert 'acquiring_path' not in [c.args[0] for c in fake.record.call_args_list]
    assert any(c.args[0] == 'racing' and c.kwargs['pace_mode'] == 'full'
               for c in fake.record.call_args_list)
