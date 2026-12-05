"""Map reuse, common tuning and retained model results without ROS or driving."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image
import pytest
import yaml

from autodrive_roboracer.map_library import describe_source, list_maps, list_generated, save_map
from autodrive_roboracer.planning_settings import TUNING_DEFAULTS, validate_tuning, planning_vehicle
from autodrive_roboracer.racing_manager import command
from autodrive_roboracer.racing_reference import SpeedLimits, speed_profile
from autodrive_roboracer.saved_map_planning import generate_saved_map
from autodrive_roboracer.track_geometry import stored_planning_config, TrackMap, load_validated_path
from autodrive_roboracer.minimum_curvature import optimize_line
from test_track_planning import ring, circle
from test_lap_time_planning import synthetic_corridor


def source_map(base):
    source = base/'diagnostics/launcher_map_example'
    folder = source/'mapping'
    folder.mkdir(parents=True)
    grid = ring()
    Image.fromarray(np.flipud(grid.free.astype('uint8')*255)).save(folder/'ring.png')
    (folder/'ring.yaml').write_text(yaml.safe_dump(dict(image='ring.png', resolution=grid.resolution,
        origin=grid.origin.tolist(), negate=0, occupied_thresh=.65, free_thresh=.25)))
    events = [dict(phase='starting', options=dict(track_id='track_2', meters_per_encoder_unit=.059)),
              dict(phase='mapping', initial_pose=[0., 0., 0.]),
              dict(phase='planning', map_prefix='/workspace/mapping/ring', clockwise=True,
                   initial_pose=[5., 2., 0.])]
    (source/'session.jsonl').write_text('\n'.join(json.dumps(row) for row in events)+'\n')
    (base/'config').mkdir()
    shutil.copyfile(Path(__file__).parents[1]/'config/racing_combined.yaml', base/'config/racing_combined.yaml')
    return source.relative_to(base).as_posix()


def test_saved_map_is_independent_of_recording_and_retains_direction_and_start(tmp_path):
    source = source_map(tmp_path)
    original = describe_source(tmp_path, source)
    snapshot = Path(original['map_file']).read_bytes()
    saved = save_map(tmp_path, source)
    assert Path(original['map_file']).read_bytes() == snapshot
    assert saved['clockwise'] is True and saved['planning_start'] == [5., 2., 0.]
    assert saved['source'].startswith('saved_maps/')
    assert save_map(tmp_path, source)['map_id'] == saved['map_id']
    shutil.rmtree(tmp_path/source)
    restored = describe_source(tmp_path, saved['source'])
    assert TrackMap.load(restored['map_file']).free.any()
    assert len(list_maps(tmp_path, 'track_2')) == 1
    assert list_maps(tmp_path, 'another_track') == []
    with pytest.raises(ValueError, match='workspace'):
        describe_source(tmp_path, '../outside')


def test_saved_map_yaml_keeps_fingerprint_bytes_under_windows_newline_translation(tmp_path, monkeypatch):
    import hashlib
    source = source_map(tmp_path)
    original_write = Path.write_text
    def windows_write(path, data, *args, **kwargs):
        if path.suffix == '.yaml':
            path.write_bytes(data.replace('\r\n', '\n').replace('\n', '\r\n').encode('utf-8'))
            return len(data)
        return original_write(path, data, *args, **kwargs)
    monkeypatch.setattr(Path, 'write_text', windows_write)
    saved = save_map(tmp_path, source)
    metadata_file = Path(saved['map_file'])
    raw = metadata_file.read_bytes()
    assert b'\r' not in raw
    image = metadata_file.parent/yaml.safe_load(raw)['image']
    fingerprint = hashlib.sha256(raw+image.read_bytes()).hexdigest()
    assert TrackMap.load(metadata_file).source_hash == fingerprint


@pytest.mark.parametrize('mode', ['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def test_all_generators_reuse_one_map_with_same_tuning_and_publish_separate_paths(tmp_path, mode):
    source = source_map(tmp_path)
    saved = save_map(tmp_path, source)
    tuning = dict(TUNING_DEFAULTS, safety_margin=.08, localization_margin=.12,
                  maximum_speed=5., maximum_turn_speed=1.5, lateral_acceleration=4., steering_rate=.8)
    row = generate_saved_map(tmp_path, saved['source'], tmp_path/'diagnostics'/('plan_'+mode), mode,
                              tuning, planning_timeout=15., search_seconds=.001, progress_interval=.1)
    records = list_generated(tmp_path, saved['source'])
    assert len(records) == 1 and records[0]['generator'] == mode
    assert list_generated(tmp_path, source)[0]['map_id'] == row['map_id']
    route = Path(records[0]['directory'])
    from autodrive_roboracer.path_settings import read_path_settings
    recovered = read_path_settings(tmp_path, route)
    assert recovered['tuning'] == tuning
    assert not recovered['missing']
    assert recovered['planning_settings'] == dict(planning_timeout=15., search_seconds=.001, progress_interval=.1)
    vehicle = stored_planning_config(route/'path.npz')
    assert asdict(vehicle) == asdict(planning_vehicle(tuning))
    assert load_validated_path(route/'path.npz', TrackMap.load(saved['map_file']), vehicle)
    with np.load(route/'speed_profile.npz') as profile:
        assert max(profile['velocity']) <= 1.5+1e-9
        limits = json.loads(str(profile['limits']))
        assert limits['strategy'] == mode and limits['maximum'] == 5.
        assert limits['steering_rate'] == .8 and limits['lateral_acceleration'] == 4.
    controller = yaml.safe_load((route/'controller_config.yaml').read_text())['nmpc_tracker']['ros__parameters']
    assert controller['maximum_turn_speed'] == 1.5
    assert row['tuning'] == tuning and not row['simulator_validated']
    # Regeneration never turns an unmeasured model result into a measured lap.
    assert not (tmp_path/'saved_profiles').exists()
    assert not (tmp_path/'diagnostics/plan_original/bridge.pid').exists()


@pytest.mark.parametrize('mode', ['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def test_turn_cap_default_preserves_existing_envelope_and_tuned_cap_limits_bends(mode):
    s = np.arange(100)*.1
    curvature = np.r_[np.zeros(40), np.full(30, .3), np.zeros(30)]
    limits = SpeedLimits(maximum=12., friction=1., grip_fraction=.95, lateral_acceleration=6., strategy=mode)
    baseline = speed_profile(s, curvature, 10., limits)
    np.testing.assert_array_equal(speed_profile(s, curvature, 10., replace(limits, maximum_turn_speed=12.)), baseline)
    slowed = speed_profile(s, curvature, 10., replace(limits, maximum_turn_speed=1.))
    assert np.max(slowed[40:70]) <= 1.
    assert max(slowed[:40]) > 1.


def test_seed_selection_retains_fastest_validated_candidate_instead_of_latest_curvature(tmp_path):
    grid, corridor = synthetic_corridor()
    scored = []

    def score(path):
        # Model an earlier safe seed being faster than later curvature-only descent.
        scored.append(path.points.copy())
        return 10.+len(scored)

    path, _, report = optimize_line(grid, corridor, replace(planning_vehicle(), max_iterations=3),
                                     candidate_score=score)
    assert len(scored) > 1
    np.testing.assert_array_equal(path.points, scored[0])
    assert report['seed_selection'] == 'predicted_lap_time'
    assert report['seed_estimated_lap_s'] == 11.
    assert report['validation']['valid']


@pytest.mark.parametrize('mode', ['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def test_shared_tuning_reaches_both_map_and_offline_commands(mode):
    tuning = dict(TUNING_DEFAULTS, maximum_speed=8., lateral_acceleration=4.)
    live = command('map', 'track_2', 3, '', '/tmp/live', mode, tuning=tuning)
    assert 'planning_lateral_acceleration:=4.0' in live
    assert 'maximum_pace:=8.0' in live
    offline = command('plan', 'track_2', 3, '', '/tmp/plan', mode,
                       map_source='saved_maps/example', tuning=tuning)
    assert offline[offline.index('--generator')+1] == mode
    assert json.loads(offline[offline.index('--tuning-json')+1]) == tuning
    assert offline[offline.index('--source')+1] == 'saved_maps/example'


@pytest.mark.parametrize('values', [dict(safety_margin=-1), dict(maximum_speed=13),
                                   dict(steering_rate=float('nan')), dict(grip_fraction=2)])
def test_invalid_tuning_is_rejected_before_work_starts(values):
    with pytest.raises(ValueError):
        validate_tuning(values)
