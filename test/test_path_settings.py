"""Recorded settings can be inspected/reused without YAML, ROS or archive mutation."""
import json
from pathlib import Path

import pytest

from autodrive_roboracer.path_settings import read_path_settings, settings_text, controller_scalars
from autodrive_roboracer.race_presets import seal


def test_real_record_links_11_second_plan_to_measured_personal_best():
    base = Path(__file__).resolve().parents[1]
    preset = base/'saved_profiles/track_2_12p1423s_20261029T041753Z'
    snapshot = read_path_settings(base, preset, verified=True)
    generated = read_path_settings(base, base/'generated_paths'/snapshot['map_source'].split('/')[-1]/
                                   'launcher_plan_20261028T191955_093198Z_minimum_time')
    assert snapshot['measured_lap_s'] == 12.1423
    assert generated['estimated_lap_s'] == pytest.approx(11.123271836577736)
    assert snapshot['generator'] == generated['generator'] == 'minimum_time'
    assert snapshot['tuning'] == generated['tuning']
    assert snapshot['tuning']['acceleration'] == 3.
    assert snapshot['tuning']['friction'] == 1.2
    assert snapshot['tuning']['coast_deceleration'] == 1.7
    assert snapshot['tuning']['steering_rate'] == 1.2
    assert snapshot['meters_per_encoder_unit'] == .059
    assert generated['meters_per_encoder_unit'] == .059
    assert not snapshot['missing']


def test_verified_runtime_overrides_generation_and_keeps_unknown_fields_unknown(tmp_path):
    root = tmp_path/'saved_profiles/example'
    (root/'evidence').mkdir(parents=True)
    (root/'manifest.json').write_text(json.dumps(dict(track_id='track_2', best_unity_lap_s=12.)))
    (root/'evidence/generated_run.json').write_text(json.dumps(dict(generator='straight_sprint',
        tuning=dict(acceleration=3., lidar_obstacle_guard=True),
        runtime_options=dict(lidar_obstacle_guard=False))))
    (root/'controller.yaml').write_text('race_driver:\n  ros__parameters:\n    acceleration: 2.5\n')
    seal(root)
    before = {p: p.read_bytes() for p in root.rglob('*') if p.is_file()}
    snapshot = read_path_settings(tmp_path, root, verified=True)
    assert snapshot['tuning']['acceleration'] == 2.5
    assert snapshot['tuning']['lidar_obstacle_guard'] is False
    assert 'safety_margin' in snapshot['missing']
    assert 'not recorded' in settings_text(snapshot)
    assert before == {p: p.read_bytes() for p in before}
    (root/'controller.yaml').write_text('changed')
    with pytest.raises(ValueError, match='checksum mismatch'):
        read_path_settings(tmp_path, root, verified=True)


def test_scalar_reader_ignores_other_yaml_structures():
    values = controller_scalars('race_driver:\n  ros__parameters:\n    acceleration: 3.0 # units\n'
        '    trust_speed_profile: false\n    nested:\n      acceleration: 9\nother:\n'
        '  ros__parameters_unused:\n    acceleration: 7\n')
    assert values == dict(acceleration=3., trust_speed_profile=False)


def test_reject_settings_outside_selected_library(tmp_path):
    with pytest.raises(ValueError, match='appropriate library'):
        read_path_settings(tmp_path, tmp_path/'diagnostics/random')
