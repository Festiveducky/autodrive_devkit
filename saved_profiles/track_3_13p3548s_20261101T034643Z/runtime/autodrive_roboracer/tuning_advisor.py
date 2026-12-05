"""Local, measured-outcome coordinate search; never generates or drives a trial."""
from collections import defaultdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path, PurePosixPath
import statistics
import uuid

from autodrive_roboracer.path_settings import controller_scalars, read_path_settings, settings_from_records
from autodrive_roboracer.planning_settings import TUNING_DEFAULTS, TUNING_LABELS, RUNTIME_OPTIONS, validate_tuning
from autodrive_roboracer.race_records import CleanLapBest

# Bounds limit exploratory steps, not existing manually chosen baselines.
AXES = dict(acceleration=(.5, 5., .15), lateral_acceleration=(2., 8., .2),
            coast_deceleration=(.5, 3.5, .1), steering_rate=(.4, 2., .05),
            maximum_turn_speed=(1., 12., .3), maximum_speed=(2., 12., .3),
            grip_fraction=(.5, 1., .02), friction=(.5, 1.4, .03))


def _read(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}


def _events(path):
    if path.exists():
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                try:
                    yield json.loads(line)
                except ValueError:
                    continue


def _positive(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value > 0


def tuning_key(tuning):
    return tuple((key, round(float(tuning[key]), 8)) for key in TUNING_DEFAULTS)


def context_key(snapshot):
    values = controller_scalars(snapshot['controller_text'])
    ignored = set(TUNING_DEFAULTS) | {'enabled', 'pace', 'map_file', 'path_file', 'output_dir',
                                     'use_sim_time', 'speed_profile_strategy', 'clearance_slack_max'}
    return json.dumps({key: value for key, value in values.items() if key not in ignored}, sort_keys=True)


def _run_snapshot(base, run, events):
    record = _read(run/'generated_run.json')
    if not record:
        preset = next((e.get('preset') for e in events if e.get('preset')), None)
        if preset:
            return read_path_settings(base, base/'saved_profiles'/preset, verified=True)
        options = next((e.get('options', {}) for e in events if e.get('phase') == 'starting'), {})
        record = dict(generator=options.get('path_generator'), tuning={
            key: options['planning_'+key] for key in TUNING_DEFAULTS if 'planning_'+key in options})
        record['track_id'] = options.get('track_id')
    drivers = sorted(run.glob('driver*_parameters.yaml'), key=lambda p: p.stat().st_mtime_ns)
    if not drivers:
        raise ValueError('No effective driving parameters')
    calibration = _read(run/'odometry/encoder_calibration.json').get('meters_per_encoder_unit')
    metadata = dict(record)
    if calibration is not None:
        metadata['meters_per_encoder_unit'] = calibration
    return settings_from_records(base, run, metadata, record, _read(run/'racing_line/report.json'),
                                 drivers[-1].read_text(encoding='utf-8'))


def run_outcome(run, events):
    """Reconstruct clean rolling laps; never use Unity's cached best/last alone."""
    best, clean_laps, collisions = CleanLapBest(), [], 0
    counts, epochs, reasons, gaps = [], set(), set(), []
    started = False
    for row in _events(run/'evaluation.jsonl'):
        telemetry, control = row.get('lap_state'), row.get('control', {})
        started |= bool(control.get('enabled'))
        if not started:
            continue
        if telemetry:
            epochs.add(telemetry.get('epoch'))
            count = telemetry.get('collision_count')
            if isinstance(count, (int, float)):
                counts.append(count)
            candidate = best.observe(telemetry, control)
            if candidate:
                clean_laps.append(candidate['lap_s'])
        if control.get('enabled'):
            reasons.add(str(control.get('reason', '')))
            if _positive(control.get('control_dt_s')):
                gaps.append(control['control_dt_s'])
    if counts:
        # Increases, rather than the absolute counter, handle a nonzero reset/start.
        collisions = sum(max(0, b-a) for a, b in zip(counts, counts[1:]))
    finished = events[-1].get('phase') == 'finished'
    candidate = _read(run/'best_candidate.json')
    # Supervisor candidates were checked continuously at runtime, with stronger
    # sampling than evaluation.jsonl; valid only for a normally finished session.
    if finished and _positive(candidate.get('lap_s')):
        clean_laps.append(candidate['lap_s'])
    terminal = str(events[-1].get('reason', ''))
    reset = len(epochs) > 1 or any(b < a for a, b in zip(counts, counts[1:]))
    if collisions:
        outcome = 'collision'
    elif reset:
        outcome = 'reset'
    elif finished and clean_laps:
        outcome = 'success'
    elif 'tracking error or body clearance' in terminal:
        outcome = 'safety_stop'
    elif any(word in terminal.lower() for word in ('bridge', 'timeout', 'localization', 'odometry', 'projection')):
        outcome = 'input_or_localization_failure'
    else:
        outcome = 'unscored'
    return dict(outcome=outcome, lap_s=min(clean_laps) if clean_laps else None,
                collisions=int(collisions), reason=terminal,
                max_control_gap_s=max(gaps, default=None),
                obstacle_guard_observed=any('LiDAR obstacle' in r for r in reasons))


def collect_history(base, map_source, generator):
    from autodrive_roboracer.map_library import describe_source, saved_map_copy, recorded_map_conversion
    base = Path(base).resolve()
    item = saved_map_copy(base, map_source) or describe_source(base, map_source)
    conversion = recorded_map_conversion(base, item)
    map_id = item.get('map_id')
    if not map_id:
        raise ValueError('Save the selected map first so results have a stable map identity.')
    rows, warnings, seen = [], [], set()

    def compatible(snapshot):
        return (snapshot['track_id'] == item['track_id'] and snapshot['generator'] == generator
                and (snapshot.get('map_id') == map_id or
                     str(snapshot.get('map_sha256') or '').startswith(map_id.rsplit('_', 1)[-1]))
                and snapshot.get('meters_per_encoder_unit') is not None
                and math.isclose(snapshot['meters_per_encoder_unit'], conversion, rel_tol=0, abs_tol=1e-10)
                and not snapshot['missing'])

    for run in sorted((base/'diagnostics').glob('launcher_*')):
        events = list(_events(run/'session.jsonl'))
        if not events or events[-1].get('phase') not in ('finished', 'stopped'):
            continue  # Active/interrupted runs are not failed parameter trials.
        try:
            snapshot = _run_snapshot(base, run, events)
            if not compatible(snapshot):
                continue
            outcome = run_outcome(run, events)
            rows.append(dict(outcome, run=run.name, wall_time=float(events[0].get('wall_time', 0)),
                             snapshot=snapshot))
            seen.add(run.name)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            warnings.append(run.name+': '+str(exc))
    # A verified record remains usable if its original diagnostic folder is gone.
    # Never count the source run and its promoted archive as separate successes.
    for file in sorted((base/'saved_profiles').glob('*/manifest.json')):
        try:
            manifest = _read(file)
            source = PurePosixPath(manifest.get('source_recording', '')).name
            if source and source in seen:
                continue
            snapshot = read_path_settings(base, file.parent, verified=True)
            if not compatible(snapshot) or not _positive(snapshot['measured_lap_s']):
                continue
            source_event = next(_events(file.parent/'evidence/session.jsonl'), {})
            rows.append(dict(run=source or file.parent.name, wall_time=source_event.get('wall_time', file.stat().st_mtime),
                             snapshot=snapshot, outcome='success', lap_s=snapshot['measured_lap_s'],
                             collisions=0, reason='verified archive; source diagnostics unavailable',
                             max_control_gap_s=None, obstacle_guard_observed=None))
            seen.add(source or file.parent.name)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            warnings.append(file.parent.name+': '+str(exc))
    explored = []
    for file in sorted((base/'generated_paths').glob('*/*/generation.json')):
        try:
            snapshot = read_path_settings(base, file.parent)
            if compatible(snapshot):
                explored.append(dict(tuning=snapshot['tuning'], context=context_key(snapshot),
                                     source=file.parent.name, kind='generated'))
        except (ValueError, OSError, KeyError, TypeError) as exc:
            warnings.append(file.parent.name+': '+str(exc))
    for file in sorted((base/'diagnostics/tuning_suggestions').glob('*.json')):
        try:
            previous = _read(file)
            snapshot, old_scope = previous['snapshot'], previous['scope']
            if (old_scope.get('map_id') == map_id and old_scope.get('generator') == generator
                    and math.isclose(old_scope.get('meters_per_encoder_unit', 0), conversion,
                                     rel_tol=0, abs_tol=1e-10)):
                validate_tuning(snapshot['tuning'])
                if set(snapshot['tuning']) == set(TUNING_DEFAULTS):
                    explored.append(dict(tuning=snapshot['tuning'], context=context_key(snapshot),
                                         source=file.name, kind='suggested'))
        except (ValueError, OSError, KeyError, TypeError) as exc:
            warnings.append(file.name+': '+str(exc))
    return rows, dict(map_id=map_id, map_source=item['source'], track_id=item['track_id'],
                      generator=generator, meters_per_encoder_unit=conversion,
                      explored_settings=explored, warnings=warnings)


def propose(history, scope, current_tuning=None):
    """Choose a measured baseline, then one untested local coordinate step."""
    groups = defaultdict(list)
    for row in history:
        snapshot = row['snapshot']
        validate_tuning(snapshot['tuning'])
        if set(snapshot['tuning']) != set(TUNING_DEFAULTS):
            continue
        groups[(context_key(snapshot), tuning_key(snapshot['tuning']))].append(row)
    measured = []
    for (context, key), rows in groups.items():
        successes = [r['lap_s'] for r in rows if r['outcome'] == 'success' and _positive(r['lap_s'])]
        if successes:
            unsafe = sum(r['outcome'] in ('collision', 'safety_stop') for r in rows)
            measured.append((unsafe, statistics.median(successes), context, key, rows))
    if not measured:
        raise ValueError('No completed clean measured lap with full settings for this map, generator and calibration. '
                         'Complete a clean run first; estimated times and interrupted runs are not tuning successes.')
    # Prefer any demonstrated collision-free configuration before an unstable one.
    chosen = min(measured, key=lambda r: (r[0] > 0, r[1], r[0]))
    baseline_selection = 'best_measured'
    if current_tuning is not None:
        current_tuning = validate_tuning(current_tuning)
        current_key = tuning_key(current_tuning)
        matches = [row for row in measured if row[3] == current_key and row[0] == 0]
        if matches:
            chosen = min(matches, key=lambda r: r[1])
            baseline_selection = 'current_tested'
        else:
            baseline_selection = 'fallback_from_current'
    unsafe, baseline_time, context, key, baseline_rows = chosen
    baseline = min((r for r in baseline_rows if r['outcome'] == 'success' and _positive(r['lap_s'])),
                   key=lambda r: r['lap_s'])
    tuning = dict(baseline['snapshot']['tuning'])
    peers = [r for r in history if context_key(r['snapshot']) == context and
             all(r['snapshot']['tuning'].get(k) == tuning[k] for k in RUNTIME_OPTIONS)]
    # Exclusion is separate from scoring: an input failure or an unrun
    # generated/proposed candidate is not collision evidence, but isn't novel.
    tested = {tuning_key(r['snapshot']['tuning']) for r in peers}
    explored = [row for row in scope.get('explored_settings', []) if row['context'] == context and
                all(row['tuning'].get(k) == tuning[k] for k in RUNTIME_OPTIONS)]
    tested.update(tuning_key(row['tuning']) for row in explored)
    if current_tuning is not None:
        tested.add(tuning_key(current_tuning))
    candidates = []
    axes = dict(AXES)
    if unsafe:
        axes = dict(safety_margin=(.02, .25, .01), lateral_acceleration=(2., 8., .2))
    for rank, (axis, (low, high, step)) in enumerate(axes.items()):
        for direction in (1, -1):
            if unsafe and direction != (1 if axis == 'safety_margin' else -1):
                continue
            delta, evidence = step, []
            benefit = 0.
            for row in peers:
                other = row['snapshot']['tuning']
                changed = [k for k in TUNING_DEFAULTS if other[k] != tuning[k]]
                if changed != [axis]:
                    continue
                same_direction = (other[axis]-tuning[axis])*direction > 0
                if row['outcome'] in ('collision', 'safety_stop') and same_direction:
                    delta = min(delta, abs(other[axis]-tuning[axis])*.5)
                    evidence.append('Reduced step toward '+row['run']+' ('+row['outcome']+').')
                elif row['outcome'] == 'success' and _positive(row['lap_s']):
                    benefit += (baseline_time-row['lap_s'])*(1 if same_direction else -1)
                    evidence.append(f"{row['run']}: measured difference {baseline_time-row['lap_s']:+.4f} s.")
            if delta < step/8:
                continue
            value = round(tuning[axis]+direction*delta, 6)
            if not low <= value <= high or value == tuning[axis]:
                continue
            proposed = dict(tuning, **{axis: value})
            if tuning_key(proposed) in tested:
                continue
            score = benefit*100-rank*.05-(.3 if direction < 0 else 0)
            candidates.append((score, axis, value, proposed, evidence))
    if not candidates:
        raise ValueError('All bounded local suggestions around this baseline have already been suggested, generated '
                         'or run. Test a pending candidate or load another clean tested baseline; no duplicate was proposed.')
    _, axis, value, proposed, evidence = max(candidates, key=lambda r: r[0])
    snapshot = dict(baseline['snapshot'], tuning=proposed, map_source=scope['map_source'],
                    verified=False, estimated_lap_s=None, measured_lap_s=None,
                    name='Suggested next trial from '+baseline['run'])
    reasons = [f"Baseline median best clean lap per run: {baseline_time:.4f} s.",
               f"Change only {axis}: {tuning[axis]} -> {value}.",
               'Small untested coordinate step; runtime guards, calibration and other settings are preserved.']
    if baseline_selection == 'current_tested':
        reasons.insert(0, 'Continuing from your current GUI settings, which have completed clean measured runs.')
    elif baseline_selection == 'fallback_from_current':
        reasons.insert(0, 'Your current settings have no clean, stable measured baseline; returning to the best measured configuration.')
    reasons.append(f"Excluded {len(tested)} distinct combinations already run, generated, suggested or currently in the GUI.")
    if unsafe:
        reasons.append('No collision/clearance-stop-free baseline was available; this is a stability-oriented step.')
    reasons += evidence or ['No isolated measured comparison yet; this is exploratory, not a predicted time saving.']
    best = None
    trials = []
    for row in sorted(peers, key=lambda r: (r['wall_time'], r['run'])):
        gain = None
        if row['outcome'] == 'success' and _positive(row['lap_s']):
            gain = None if best is None else best-row['lap_s']
            best = row['lap_s'] if best is None else min(best, row['lap_s'])
        trials.append({k: row[k] for k in ('run', 'outcome', 'lap_s', 'collisions', 'reason', 'max_control_gap_s')} |
                      dict(gain_vs_previous_best_s=gain, tuning=row['snapshot']['tuning']))
    return dict(schema_version=2, scope=scope, baseline_run=baseline['run'], baseline_median_lap_s=baseline_time,
                baseline_selection=baseline_selection, excluded_settings_count=len(tested),
                requested_current_tuning=current_tuning,
                change=dict(parameter=axis, before=tuning[axis], after=value), snapshot=snapshot,
                reasons=reasons, trials=trials, excluded_context_trials=len(history)-len(peers))


def suggest_next(base, map_source, generator, current_tuning=None):
    history, scope = collect_history(base, map_source, generator)
    result = propose(history, scope, current_tuning=current_tuning)
    folder = Path(base)/'diagnostics/tuning_suggestions'
    folder.mkdir(parents=True, exist_ok=True)
    file = folder/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_')+uuid.uuid4().hex[:8]+'.json')
    file.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    result['report_file'] = str(file)
    return result


def suggestion_text(result):
    rows = ['Next parameter trial — based on measured runs',
            'Map: '+str(result['scope'].get('map_id')),
            'Generator: '+str(result['scope']['generator']), '', *result['reasons'], '',
            'Proposed GUI settings:']
    rows += [TUNING_LABELS.get(key, key.replace('_', ' '))+': '+str(value)
             for key, value in result['snapshot']['tuning'].items()]
    rows += ['Recorded calibration (unchanged): '+str(result['snapshot'].get('meters_per_encoder_unit')),
             '',
            'Positive gain means faster than the preceding measured best; negative means slower.',
            'Times below are measured clean laps, never model estimates.', '']
    for row in result['trials']:
        lap = f"{row['lap_s']:.4f} s" if row['lap_s'] is not None else 'no clean lap'
        gain = row['gain_vs_previous_best_s']
        gain_text = f"{gain:+.4f} s" if gain is not None else 'unavailable'
        rows.append(f"{row['run']}\n  {row['outcome']} | {lap} | collisions {row['collisions']} | "
                    'gain '+gain_text)
    rows += ['', 'Input/localization failures and incomplete runs do not count as parameter collisions.',
             'Collision results may involve localization/timing; the advisor does not claim parameter causation.',
             'Different generated curves/runtime versions can affect outcomes even with identical settings.',
             f"Other controller contexts excluded: {result['excluded_context_trials']}. "
             'Other maps, generators, calibrations and runtime guard modes are not compared.',
             'Generated/past suggestions are excluded from novelty, but never scored as measured successes or collisions.',
             'Load the suggestion, generate a new path, then run it yourself to obtain feedback.',
             'Report: '+result.get('report_file', '')]
    return '\n'.join(rows)
