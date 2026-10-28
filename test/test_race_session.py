"""Exercise orchestration without launching actuators or relying on Unity."""

import importlib.util
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

pytestmark = pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')


def session(directory):
    from autodrive_roboracer.race_session_node import RaceSession
    fake = MagicMock()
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
                   'filtered_odometry': {'pose': [0., 0., 0.]}}
    fake.receipts = {}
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


@pytest.mark.parametrize('generator', ['original', 'straight_sprint', 'minimum_time'])
def test_one_run_handoff_preserves_bridge_odometry_and_stopped_pose(tmp_path, generator):
    cls, fake, order = session(tmp_path)
    fake.options['path_generator'] = generator
    loop = SimpleNamespace(distance=25., clockwise=False, points=[[0., 0., 0.]],
                           observe=lambda p: False)
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate') as generate, \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.subprocess.run') as optimize:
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
            patch('autodrive_roboracer.race_session_node.subprocess.run'):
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
            patch('autodrive_roboracer.race_session_node.subprocess.run'):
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


def test_lap_return_is_latched_until_a_clear_coasting_location(tmp_path):
    cls, fake, order = session(tmp_path)
    fake.values['mapping']['tracking_valid'] = True
    observe = MagicMock(side_effect=[False, True, False])
    loop = SimpleNamespace(distance=25., clockwise=False, points=[], observe=observe)
    fake.handoff_ready.side_effect = [False, True]

    def wait(predicate, *args):
        if getattr(predicate, '__name__', '') == 'returned':
            assert not predicate()
            assert predicate()  # Return need not occur again at the better stop location.
            order.append(('coasting location accepted',))

    fake.wait.side_effect = wait
    with patch('autodrive_roboracer.race_session_node.LoopClosure', return_value=loop), \
            patch('autodrive_roboracer.race_session_node.generate'), \
            patch('autodrive_roboracer.race_session_node.get_package_prefix',
                  return_value='/tmp'), \
            patch('autodrive_roboracer.race_session_node.subprocess.run'):
        cls.run(fake)
    assert fake.handoff_ready.call_count == 2
    assert order.index(('coasting location accepted',)) < order.index(('stop', 'driver'))


def test_refuses_an_existing_stack_before_spawning(tmp_path):
    cls, fake, order = session(tmp_path)
    fake.get_node_names.return_value = ['autodrive_bridge']
    with pytest.raises(RuntimeError, match='existing stack'):
        cls.run(fake)
    assert order == []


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
            patch('autodrive_roboracer.race_session_node.subprocess.run'):
        cls.run(fake)
    assert requests == [6.1]
    assert 'acquiring_path' not in [c.args[0] for c in fake.record.call_args_list]
    assert any(c.args[0] == 'racing' and c.kwargs['pace_mode'] == 'full'
               for c in fake.record.call_args_list)
