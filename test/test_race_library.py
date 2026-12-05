"""Clean-lap promotion, immutable archives and launcher ownership regressions."""

import json
from pathlib import Path
import shutil

import pytest

from autodrive_roboracer.race_presets import best_for_track, seal, verify, safe_name
from autodrive_roboracer.race_records import CleanLapBest, lap_state
from autodrive_roboracer import racing_manager


HEALTHY = dict(enabled=True, input_ready=True, fault='', localization_recovery=False,
               startup_path_acquisition=False, tracking_error_m=.04, pace_m_s=6.)


def packet(stamp, laps, duration=10., epoch=0, collisions=0):
    return lap_state(stamp, epoch, laps, duration, collisions)


def test_first_crossing_is_skipped_then_elapsed_time_matches_new_lap():
    best = CleanLapBest()
    assert best.observe(packet(5, 0), HEALTHY) is None
    assert best.observe(packet(10, 1, 200), HEALTHY) is None  # mapping/planning included
    assert best.observe(packet(19, 1), HEALTHY) is None
    assert best.observe(packet(20, 2), HEALTHY)['lap_s'] == 10.
    assert best.observe(packet(31, 3, 11), HEALTHY) is None  # slower
    assert best.observe(packet(40, 4, 9), HEALTHY)['lap_s'] == 9.


def test_completion_mode_saves_completed_lap_despite_tracking_margin_excursion():
    control = dict(HEALTHY,race_completion_mode=True,tracking_error_m=.2)
    best=CleanLapBest()
    best.observe(packet(5,0),control)
    best.observe(packet(10,1),control)
    best.observe(packet(15,1),control)
    result=best.observe(packet(20,2),control)
    assert result['lap_s']==10.
    assert 'tracking error is diagnostic' in result['selection_policy']


def test_prestart_pace_change_does_not_disqualify_first_complete_rolling_lap():
    best=CleanLapBest()
    best.observe(packet(1,0),dict(HEALTHY,enabled=False,pace_m_s=.5))
    racing=dict(HEALTHY,pace_m_s=12.)
    best.observe(packet(3,0),racing)
    assert best.observe(packet(10,1),racing) is None
    assert best.observe(packet(20,2),racing)['lap_s']==10.


@pytest.mark.parametrize('bad', [dict(fault='invalid inputs'),dict(input_ready=False)])
def test_completion_mode_does_not_save_faulted_or_unusable_input_laps(bad):
    control=dict(HEALTHY,race_completion_mode=True,tracking_error_m=.2)
    best=CleanLapBest()
    best.observe(packet(5,0),control)
    best.observe(packet(10,1),control)
    best.observe(packet(15,1),dict(control,**bad))
    assert best.observe(packet(20,2),control) is None


@pytest.mark.parametrize('bad', [
    dict(fault='collision'), dict(input_ready=False), dict(localization_recovery=True),
    dict(startup_path_acquisition=True), dict(tracking_error_m=.3), dict(pace_m_s=7.),
])
def test_unhealthy_or_mixed_pace_lap_is_not_saved(bad):
    best = CleanLapBest()
    best.observe(packet(5, 0), HEALTHY)
    best.observe(packet(10, 1), HEALTHY)
    best.observe(packet(15, 1), dict(HEALTHY, **bad))
    assert best.observe(packet(20, 2), HEALTHY) is None


@pytest.mark.parametrize('bad', [
    packet(15, 0, epoch=1), packet(15, 1, collisions=1), packet(9, 1), packet(30, 3),
])
def test_reset_collision_backwards_clock_and_skipped_crossings_do_not_promote(bad):
    best = CleanLapBest()
    best.observe(packet(5, 0), HEALTHY)
    best.observe(packet(10, 1), HEALTHY)
    best.observe(bad, HEALTHY)
    assert best.best is None


def test_duplicate_packets_do_not_create_a_completed_lap():
    best = CleanLapBest()
    best.observe(packet(5, 0), HEALTHY)
    for _ in range(20):
        best.observe(packet(5, 0), HEALTHY)
    assert best.best is None
    assert lap_state(1, 0, 0, float('inf'), 0)['last_lap_time_s'] is None


def test_inherited_best_and_mismatched_last_lap_are_not_used():
    best = CleanLapBest()
    best.observe(packet(5, 0), HEALTHY)
    best.observe(packet(10, 1), HEALTHY)
    assert best.observe(packet(20, 2, 4.5), HEALTHY) is None


def test_checksum_and_track_comparison(tmp_path):
    for name, track, lap in [('a', 'first', 7.3), ('b', 'first', 7.4), ('c', 'second', 13.2)]:
        folder = tmp_path/name
        folder.mkdir()
        (folder/'manifest.json').write_text(json.dumps(dict(
            preset=name, track_id=track, best_unity_lap_s=lap)))
        seal(folder)
        assert verify(folder) == 1
    assert best_for_track(tmp_path, 'first')['preset'] == 'a'
    assert best_for_track(tmp_path, 'second')['preset'] == 'c'
    assert best_for_track(tmp_path, 'new') is None
    (tmp_path/'a/manifest.json').write_text('{}')
    with pytest.raises(ValueError, match='checksum'):
        verify(tmp_path/'a')


def test_snapshot_paths_cannot_escape_and_staging_is_not_listed(tmp_path):
    outside = tmp_path/'outside'
    outside.write_text('private')
    folder = tmp_path/'preset'
    folder.mkdir()
    (folder/'SHA256SUMS').write_text('abc  ../outside\n')
    with pytest.raises(ValueError, match='outside'):
        verify(folder)
    for value in ('../other', '/tmp/track', 'x; echo unsafe', ''):
        with pytest.raises(ValueError):
            safe_name(value)


def test_stop_ignores_recycled_pid_and_only_signals_owned_manager(tmp_path, monkeypatch):
    state = tmp_path/'state.json'
    monkeypatch.setattr(racing_manager, 'STATE', state)
    state.write_text(json.dumps(dict(pid=123, token='original')))
    monkeypatch.setattr(racing_manager, 'token', lambda pid: 'recycled')
    calls = []
    monkeypatch.setattr(racing_manager.os, 'kill', lambda *args: calls.append(args))
    racing_manager.stop()
    assert not calls
    monkeypatch.setattr(racing_manager, 'token', lambda pid: 'original')
    racing_manager.stop()
    assert calls == [(123, racing_manager.signal.SIGINT)]


def test_map_command_has_three_laps_explicit_track_and_no_shell_interpolation():
    cmd = racing_manager.command('map', 'new_track', 3, '', Path('/tmp/run with space'))
    assert 'race_laps:=3' in cmd
    assert 'track_id:=new_track' in cmd
    assert 'output_dir:=/tmp/run with space' in cmd
    with pytest.raises(ValueError):
        racing_manager.command('map', 'track; touch /tmp/oops', 3, '', Path('/tmp/run'))


def test_checked_in_presets_have_intact_hashes_and_exact_velocity_envelopes():
    from autodrive_roboracer.preset_replay import validate_envelope
    library = Path(__file__).resolve().parents[1]/'saved_profiles'
    for manifest in library.glob('*/manifest.json'):
        root = manifest.parent
        assert verify(root) > 10
        validate_envelope(root, json.loads(manifest.read_text()))


def test_freeze_copies_validated_assets_and_never_overwrites(tmp_path):
    from autodrive_roboracer.race_presets import freeze
    from autodrive_roboracer.preset_replay import validate_envelope
    source = Path(__file__).resolve().parents[1]/'saved_profiles/13p26s_20261027'
    manifest = json.loads((source/'manifest.json').read_text())
    params = {key: source/'parameters'/(key+'_parameters.yaml')
              for key in ('bridge', 'frontend', 'ekf', 'localizer', 'monitor')}
    import yaml
    external = tmp_path/'global_calibration.json'
    external.write_text(json.dumps(dict(meters_per_encoder_unit=.061)))
    frontend = tmp_path/'frontend.yaml'
    frontend.write_text(yaml.safe_dump(dict(local_odometry_node=dict(ros__parameters=dict(
        meters_per_encoder_unit=0., encoder_calibration_file=str(external),
        refine_encoder_scale=True)))))
    params['frontend'] = frontend
    args = (tmp_path, 'new_track', source, source/manifest['map_file'], source/'route',
            source/'controller.yaml', params, manifest['initial_pose'], manifest['pace_m_s'],
            .059, 13.2)
    output = freeze(*args, name='new_best')
    assert verify(output) > 10
    assert not list(tmp_path.glob('.staging_*'))
    recorded = json.loads((output/'encoder_calibration.json').read_text())
    assert recorded['meters_per_encoder_unit'] == .059 and recorded['frozen']
    saved_frontend = next(iter(yaml.safe_load(
        (output/'parameters/frontend_parameters.yaml').read_text()).values()))['ros__parameters']
    assert saved_frontend['meters_per_encoder_unit'] == .059
    assert saved_frontend['encoder_calibration_file'] == ''
    assert saved_frontend['refine_encoder_scale'] is False
    external.write_text(json.dumps(dict(meters_per_encoder_unit=.065)))
    assert verify(output) > 10
    assert json.loads(external.read_text())['meters_per_encoder_unit'] == .065
    validate_envelope(output, json.loads((output/'manifest.json').read_text()))
    with pytest.raises(FileExistsError):
        freeze(*args, name='new_best')


def test_finished_session_promotes_faster_candidate_and_keeps_original(tmp_path):
    from autodrive_roboracer.race_presets import save_session_best
    source = Path(__file__).resolve().parents[1]/'saved_profiles/13p26s_20261027'
    manifest = json.loads((source/'manifest.json').read_text())
    run, library = tmp_path/'run', tmp_path/'library'
    run.mkdir()
    old = library/'original'
    old.mkdir(parents=True)
    original = json.dumps(dict(track_id='track_2', preset='original', best_unity_lap_s=13.2597))
    (old/'manifest.json').write_text(original)
    shutil.copytree(source/'route', run/'racing_line')
    for key in ('bridge', 'frontend', 'ekf', 'localizer', 'monitor'):
        shutil.copy2(source/'parameters'/(key+'_parameters.yaml'), run/(key+'_parameters.yaml'))
    import yaml
    global_calibration = tmp_path/'current_calibration.json'
    global_calibration.write_text(json.dumps(dict(meters_per_encoder_unit=.065)))
    frontend_file = run/'frontend_parameters.yaml'
    frontend = yaml.safe_load(frontend_file.read_text())
    next(iter(frontend.values()))['ros__parameters'].update(
        meters_per_encoder_unit=0., encoder_calibration_file=str(global_calibration))
    frontend_file.write_text(yaml.safe_dump(frontend))
    (run/'odometry').mkdir()
    (run/'odometry/encoder_calibration.json').write_text(
        json.dumps(dict(meters_per_encoder_unit=.059)))
    shutil.copy2(source/'controller.yaml', run/'driver_2_parameters.yaml')
    (run/'best_candidate.json').write_text(json.dumps(dict(lap_s=13., pace_m_s=manifest['pace_m_s'])))
    events = [dict(phase='mapping', initial_pose=manifest['initial_pose']),
              dict(phase='planning', map_prefix=str((source/manifest['map_file']).with_suffix(''))),
              dict(phase='finished')]
    (run/'session.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    result = save_session_best(run, library, 'track_2')
    assert result['saved']
    assert verify(result['preset']) > 10
    saved_manifest = json.loads((Path(result['preset'])/'manifest.json').read_text())
    assert saved_manifest['meters_per_encoder_unit'] == .059
    assert json.loads(global_calibration.read_text())['meters_per_encoder_unit'] == .065
    assert (old/'manifest.json').read_text() == original
    assert not save_session_best(run, library, 'track_2')['saved']  # equal is not a new best
    events[-1]['phase'] = 'stopped'
    (run/'session.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    with pytest.raises(ValueError, match='normally finished'):
        save_session_best(run, library, 'different_track')
