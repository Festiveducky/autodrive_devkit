"""Generated trials remain separate until a measured clean personal best is frozen."""
import json
from pathlib import Path
import shutil

import numpy as np
import pytest
import yaml

from autodrive_roboracer.generated_replay import load_generated, snapshot_generated, command
from autodrive_roboracer.map_library import list_generated
from autodrive_roboracer.planning_settings import TUNING_DEFAULTS
from autodrive_roboracer.saved_map_planning import generate_saved_map
from autodrive_roboracer.race_records import CleanLapBest
from autodrive_roboracer.race_presets import save_session_best, verify, seal, best_for_track
from autodrive_roboracer.preset_replay import validate_envelope
from test_saved_map_planning import source_map


@pytest.fixture(scope='module', params=['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'])
def generated(request, tmp_path_factory):
    base = tmp_path_factory.mktemp('generated_'+request.param)
    source = source_map(base)
    (base/'config/encoder_calibration.json').write_text(json.dumps(dict(meters_per_encoder_unit=.059)))
    tuning = dict(TUNING_DEFAULTS, maximum_speed=5., maximum_turn_speed=2., safety_margin=.08)
    generate_saved_map(base, source, base/'diagnostics/planning', request.param, tuning,
                       planning_timeout=15., search_seconds=.001, progress_interval=.1)
    record = next((base/'generated_paths').glob('*/*/generation.json'))
    return base, record.parent.relative_to(base).as_posix()


def test_run_uses_recorded_generator_tuning_and_exact_envelope(generated):
    base, source = generated
    record = load_generated(base, source, 'track_2')
    args = command(base, source, 'track_2', base/'diagnostics/trial', 3)
    assert 'generated_directory:='+str(base/source) in args
    assert 'planning_maximum_turn_speed:=2.0' in args
    assert 'planning_safety_margin:=0.08' in args
    assert 'maximum_pace:=5.0' in args
    assert 'path_generator:='+record['generator'] in args
    assert record['meters_per_encoder_unit'] == .059
    overridden = command(base, source, 'track_2', base/'diagnostics/another_trial', 3,
                          dict(trust_speed_profile=True, lidar_obstacle_guard=False))
    assert 'planning_trust_speed_profile:=True' in overridden
    assert 'planning_lidar_obstacle_guard:=False' in overridden
    assert 'planning_safety_margin:=0.08' in overridden
    assert not (base/'saved_profiles').exists()
    with pytest.raises(ValueError, match='different track'):
        load_generated(base, source, 'wrong_track')


def test_tampered_speed_profile_is_rejected_before_starting_a_driver(generated):
    base, source = generated
    target = (base/source).with_name('tampered')
    shutil.copytree(base/source, target)
    file = target/'speed_profile.npz'
    with np.load(file) as original:
        data = {key: original[key] for key in original.files}
    data['velocity'] = data['velocity']*.5
    np.savez_compressed(file, **data)
    with pytest.raises(ValueError, match='speed profile'):
        load_generated(base, target.relative_to(base).as_posix(), 'track_2')
    (target/'generation.json').unlink()


@pytest.mark.parametrize('change,accepted', [(1e-12, True), (1e-6, False), (float('nan'), False)])
def test_portable_profile_roundoff_is_bounded(generated, change, accepted, tmp_path):
    base, source = generated
    target = (base/source).with_name('roundoff_'+tmp_path.name)
    shutil.copytree(base/source, target)
    file = target/'speed_profile.npz'
    with np.load(file) as original:
        data = {key: original[key] for key in original.files}
    data['velocity'] = data['velocity'].copy()
    data['velocity'][0] += change
    np.savez_compressed(file, **data)
    if accepted:
        load_generated(base, target.relative_to(base).as_posix(), 'track_2')
    else:
        with pytest.raises(ValueError, match='speed profile'):
            load_generated(base, target.relative_to(base).as_posix(), 'track_2')
    (target/'generation.json').unlink()


def measured_run(base, source, name, seconds, finished=True):
    run = base/'diagnostics'/name
    run.mkdir()
    record = load_generated(base, source, 'track_2')
    snapshot_generated(base, record, run)
    for key in ('bridge', 'frontend', 'ekf', 'localizer', 'monitor'):
        params = dict(meters_per_encoder_unit=.059) if key == 'frontend' else dict(use_sim_time=True)
        (run/(key+'_parameters.yaml')).write_text(yaml.safe_dump({key: dict(ros__parameters=params)}))
    shutil.copyfile(base/source/'controller_config.yaml', run/'driver_parameters.yaml')
    best = CleanLapBest()
    status = dict(enabled=True, input_ready=True, localization_recovery=False,
                  startup_path_acquisition=False, tracking_error_m=.01, pace_m_s=5.)
    candidate = None
    for lap in range(3):
        candidate = best.observe(dict(stamp_s=lap*seconds, epoch=0, lap_count=lap,
                                      last_lap_time_s=seconds, collision_count=0), status)
    assert candidate is not None
    (run/'best_candidate.json').write_text(json.dumps(candidate))
    (run/'session.jsonl').write_text(json.dumps(dict(phase='generated_path_loaded'))+'\n'+
                                    json.dumps(dict(phase='finished' if finished else 'stopped'))+'\n')
    (run/'evaluation.jsonl').write_text('{}\n')
    return run


def test_only_faster_clean_finished_measurements_become_verified_replayable_laps(generated):
    base, source = generated
    library = base/'saved_profiles'
    original = (base/source/'path.npz').read_bytes()
    first = measured_run(base, source, 'first_measurement', 10.)
    saved = save_session_best(first, library, 'track_2')
    assert saved['saved']
    preset = Path(saved['preset'])
    assert verify(preset) > 50
    manifest = json.loads((preset/'manifest.json').read_text())
    assert manifest['best_unity_lap_s'] == 10. and manifest['frozen']
    validate_envelope(preset, manifest)
    assert (preset/'evidence/generated_run.json').exists()
    assert (base/source/'path.npz').read_bytes() == original
    assert len(list_generated(base, load_generated(base, source, 'track_2')['map_source'])) == 1
    slower = measured_run(base, source, 'slower_measurement', 11.)
    assert not save_session_best(slower, library, 'track_2')['saved']
    failed = measured_run(base, source, 'failed_measurement', 8., finished=False)
    with pytest.raises(ValueError, match='normally finished'):
        save_session_best(failed, library, 'track_2')
    assert best_for_track(library, 'track_2')['best_unity_lap_s'] == 10.
    faster = measured_run(base, source, 'faster_measurement', 9.)
    assert save_session_best(faster, library, 'track_2')['saved']
    assert best_for_track(library, 'track_2')['best_unity_lap_s'] == 9.
    assert verify(preset) > 50  # Improving the record leaves the old archive intact.
