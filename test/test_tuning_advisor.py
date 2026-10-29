"""Measured feedback, separate failure classes and bounded one-axis suggestions."""
import copy
import json
from pathlib import Path

import pytest

from autodrive_roboracer.planning_settings import TUNING_DEFAULTS
from autodrive_roboracer.tuning_advisor import propose, run_outcome, collect_history, suggestion_text


def trial(name='baseline', lap=10., outcome='success', stamp=1., **changes):
    tuning = dict(TUNING_DEFAULTS, **changes)
    snapshot = dict(name=name, directory=name, verified=False, track_id='track_2',
        generator='minimum_time', tuning=tuning, missing=[], legacy_defaults=[],
        map_source='saved_maps/example', controller_text='driver:\n  ros__parameters:\n    tracking_backend: pure_pursuit\n',
        planning_settings={}, geometry={}, meters_per_encoder_unit=.059)
    return dict(run=name, wall_time=stamp, snapshot=snapshot, outcome=outcome, lap_s=lap,
                collisions=int(outcome == 'collision'), reason='', max_control_gap_s=.05)


SCOPE = dict(map_source='saved_maps/example', generator='minimum_time')


def test_one_small_change_preserves_guards_calibration_and_input_records():
    history = [trial(acceleration=3.)]
    before = copy.deepcopy(history)
    result = propose(history, SCOPE)
    assert result['change'] == dict(parameter='acceleration', before=3., after=3.15)
    assert history == before
    assert result['snapshot']['meters_per_encoder_unit'] == .059
    assert result['snapshot']['tuning']['lidar_obstacle_guard'] is True
    assert result['snapshot']['tuning']['trust_speed_profile'] is False


def test_learns_improving_direction_from_measured_time_and_reports_signed_gains():
    history = [trial('old', 10., stamp=1), trial('improved', 9.5, stamp=2, lateral_acceleration=6.2),
               trial('repeat', 9.7, stamp=3, lateral_acceleration=6.2)]
    result = propose(history, SCOPE)
    assert result['baseline_median_lap_s'] == 9.6
    assert result['change']['parameter'] == 'lateral_acceleration'
    assert result['change']['after'] == 6.4
    assert [r['gain_vs_previous_best_s'] for r in result['trials']] == [None, .5, pytest.approx(-.2)]
    assert 'measured' in suggestion_text(result)


def test_collision_boundary_halves_step_and_never_retries_failed_combination():
    history = [trial(acceleration=3.), trial('crashed', 8., 'collision', acceleration=3.15)]
    result = propose(history, SCOPE)
    assert result['baseline_run'] == 'baseline'  # Fast lap from a crashed run isn't a success.
    assert result['change']['after'] == 3.075
    assert any('Reduced step' in reason for reason in result['reasons'])


def test_input_failure_is_not_treated_as_a_parameter_collision():
    result = propose([trial(acceleration=3.), trial('lost_pose', None, 'input_or_localization_failure',
                                                  acceleration=3.15)], SCOPE)
    assert result['change']['parameter'] == 'lateral_acceleration'
    assert not any('Reduced step' in reason for reason in result['reasons'])


def test_continues_current_measured_settings_instead_of_resetting_to_old_best():
    history = [trial('old_best', 12.14, acceleration=3.),
               trial('previous', 12.33, acceleration=2.85),
               trial('current', 12.20, acceleration=2.85, lateral_acceleration=6.2)]
    current = history[-1]['snapshot']['tuning']
    result = propose(history, SCOPE, current_tuning=current)
    assert result['baseline_selection'] == 'current_tested'
    assert result['baseline_run'] == 'current'
    assert result['change'] == dict(parameter='lateral_acceleration', before=6.2, after=6.4)
    assert result['snapshot']['tuning']['acceleration'] == 2.85


def test_pending_and_past_suggestions_are_excluded_without_scoring_them():
    baseline = trial(acceleration=3.)
    first = propose([baseline], SCOPE)
    from autodrive_roboracer.tuning_advisor import context_key
    scope = dict(SCOPE, explored_settings=[dict(tuning=first['snapshot']['tuning'],
        context=context_key(first['snapshot']), kind='suggested', source='previous.json')])
    second = propose([baseline], scope)
    assert second['snapshot']['tuning'] != first['snapshot']['tuning']
    assert len(second['trials']) == 1
    assert second['baseline_median_lap_s'] == 10.


def test_unmeasured_current_values_require_explicit_fallback_and_are_not_reproposed():
    current = dict(TUNING_DEFAULTS, acceleration=2.15)
    result = propose([trial()], SCOPE, current_tuning=current)
    assert result['baseline_selection'] == 'fallback_from_current'
    assert result['snapshot']['tuning'] != current
    assert 'returning' in result['reasons'][0]


def test_exhausted_neighborhood_reports_pending_work_instead_of_repeating():
    from autodrive_roboracer.tuning_advisor import AXES, context_key
    baseline = trial()
    explored = []
    for axis, (low, high, step) in AXES.items():
        for direction in (1, -1):
            values = dict(TUNING_DEFAULTS)
            values[axis] = round(values[axis]+direction*step, 6)
            if low <= values[axis] <= high:
                explored.append(dict(tuning=values, context=context_key(baseline['snapshot']),
                                     kind='suggested', source='pending'))
    with pytest.raises(ValueError, match='no duplicate'):
        propose([baseline], dict(SCOPE, explored_settings=explored))


def test_unstable_only_baseline_gets_a_stability_step():
    result = propose([trial(), trial('collision', None, 'collision')], SCOPE)
    assert result['change'] == dict(parameter='safety_margin', before=.06, after=.07)


def test_no_estimated_or_incomplete_results_are_enough_for_a_baseline():
    with pytest.raises(ValueError, match='No completed clean'):
        propose([trial('stopped', None, 'unscored')], SCOPE)


def write_rows(path, rows):
    path.write_text(''.join(json.dumps(row)+'\n' for row in rows), encoding='utf-8')


def test_outcome_requires_clean_crossings_and_collision_counter_increase(tmp_path):
    control = dict(enabled=True, input_ready=True, localization_recovery=False,
                   startup_path_acquisition=False, tracking_error_m=.01, pace_m_s=12., control_dt_s=.05)
    rows = [dict(control=control, best_lap_time_s=1., lap_state=dict(stamp_s=i*10., epoch=0,
                lap_count=i, last_lap_time_s=10., collision_count=7)) for i in range(3)]
    write_rows(tmp_path/'evaluation.jsonl', rows)
    events = [dict(phase='finished')]
    result = run_outcome(tmp_path, events)
    assert result['outcome'] == 'success' and result['lap_s'] == 10.
    rows[-1]['lap_state']['collision_count'] = 8
    write_rows(tmp_path/'evaluation.jsonl', rows)
    assert run_outcome(tmp_path, events)['outcome'] == 'collision'
    rows = rows[:1]
    write_rows(tmp_path/'evaluation.jsonl', rows)
    assert run_outcome(tmp_path, events)['outcome'] == 'unscored'  # Cached best=1 isn't scored.


def test_a_clearance_stop_is_distinct_from_an_actual_collision(tmp_path):
    write_rows(tmp_path/'evaluation.jsonl', [])
    result = run_outcome(tmp_path, [dict(phase='stopped', reason='tracker: tracking error or body clearance exceeded')])
    assert result['outcome'] == 'safety_stop' and result['collisions'] == 0


def test_collect_ignores_active_runs_other_calibration_and_model_estimates(tmp_path):
    folder = tmp_path/'saved_maps/example'
    folder.mkdir(parents=True)
    (folder/'map.json').write_text(json.dumps(dict(map_id='example', name='example', track_id='track_2',
        source='diagnostics/original', map_file='map.yaml', initial_pose=[0, 0, 0],
        planning_start=[0, 0, 0], clockwise=False, meters_per_encoder_unit=.059)))
    record = dict(map_id='example', map_source='saved_maps/example', track_id='track_2',
                  generator='minimum_time', tuning=TUNING_DEFAULTS, meters_per_encoder_unit=.059,
                  estimated_lap_s=1.)
    for name, phase, conversion in [('success', 'finished', .059), ('active', 'racing', .059),
                                    ('wrong_scale', 'finished', .061)]:
        run = tmp_path/'diagnostics'/('launcher_'+name)
        run.mkdir(parents=True)
        (run/'generated_run.json').write_text(json.dumps(dict(record, meters_per_encoder_unit=conversion)))
        (run/'driver_parameters.yaml').write_text('driver:\n  ros__parameters:\n    acceleration: 2.0\n')
        write_rows(run/'session.jsonl', [dict(phase='starting', wall_time=1.), dict(phase=phase)])
        (run/'best_candidate.json').write_text(json.dumps(dict(lap_s=10.)))
    history, _ = collect_history(tmp_path, 'saved_maps/example', 'minimum_time')
    assert [row['run'] for row in history] == ['launcher_success']
    assert history[0]['lap_s'] == 10.
    # A promotion must not turn its same source measurement into another trial.
    from autodrive_roboracer.race_presets import seal
    archive = tmp_path/'saved_profiles/promoted'
    (archive/'evidence').mkdir(parents=True)
    (archive/'manifest.json').write_text(json.dumps(dict(track_id='track_2', best_unity_lap_s=10.,
        source_recording='/container/diagnostics/launcher_success', meters_per_encoder_unit=.059)))
    (archive/'evidence/generated_run.json').write_text(json.dumps(record))
    (archive/'controller.yaml').write_text('driver:\n  ros__parameters:\n    acceleration: 2.0\n')
    seal(archive)
    history, _ = collect_history(tmp_path, 'saved_maps/example', 'minimum_time')
    assert len(history) == 1
    # Removing source diagnostics retains one verified measured observation.
    import shutil
    shutil.rmtree(tmp_path/'diagnostics/launcher_success')
    history, _ = collect_history(tmp_path, 'saved_maps/example', 'minimum_time')
    assert len(history) == 1 and history[0]['run'] == 'launcher_success'
    assert history[0]['outcome'] == 'success'
    # Existing unrun generation and previous reports are novelty exclusions only.
    route = tmp_path/'generated_paths/example/pending'
    route.mkdir(parents=True)
    (route/'generation.json').write_text(json.dumps(dict(record, tuning=dict(TUNING_DEFAULTS, acceleration=2.15))))
    _, scope = collect_history(tmp_path, 'saved_maps/example', 'minimum_time')
    assert len(scope['explored_settings']) == 1
    assert scope['explored_settings'][0]['kind'] == 'generated'
    assert scope['explored_settings'][0]['tuning']['acceleration'] == 2.15
    from autodrive_roboracer.tuning_advisor import suggest_next
    first = suggest_next(tmp_path, 'saved_maps/example', 'minimum_time', current_tuning=TUNING_DEFAULTS)
    second = suggest_next(tmp_path, 'saved_maps/example', 'minimum_time', current_tuning=TUNING_DEFAULTS)
    assert first['snapshot']['tuning'] != second['snapshot']['tuning']
    assert len(list((tmp_path/'diagnostics/tuning_suggestions').glob('*.json'))) == 2
    assert len(first['trials']) == len(second['trials']) == 1
