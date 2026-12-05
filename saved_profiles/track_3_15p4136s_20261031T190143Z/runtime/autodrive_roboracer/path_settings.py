"""Read recorded planning/controller settings on the host without ROS or YAML deps."""
import json
from pathlib import Path
import re

from autodrive_roboracer.planning_settings import TUNING_DEFAULTS, TUNING_LABELS, RUNTIME_OPTIONS, validate_tuning


def _json(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}


def controller_scalars(text):
    """Read only scalar entries in the emitted flat ros__parameters mapping.

    Full YAML is displayed verbatim. Unsupported/nested values are not imported.
    """
    result, indent = {}, None
    for line in text.splitlines():
        if line.strip() == 'ros__parameters:':
            indent = len(line)-len(line.lstrip())
            continue
        if indent is None or not line.strip() or line.lstrip().startswith('#'):
            continue
        depth = len(line)-len(line.lstrip())
        if depth <= indent:
            break
        if depth != indent+2:
            continue
        match = re.fullmatch(r'\s*([a-zA-Z_][\w]*):\s+([^#]+?)(?:\s+#.*)?', line)
        if not match:
            continue
        key, value = match.groups()
        try:
            value = json.loads(value.strip())
        except ValueError:
            value = value.strip().strip("'\"")
        result[key] = value
    return result


def read_path_settings(base, directory, *, verified=False):
    base, root = Path(base).resolve(), Path(directory).resolve()
    library = base/('saved_profiles' if verified else 'generated_paths')
    if (not root.is_relative_to(library) or
            len(root.relative_to(library).parts) != (1 if verified else 2)):
        raise ValueError('Select a path from the appropriate library.')
    if verified:
        from autodrive_roboracer.race_presets import verify
        verify(root)
    metadata = _json(root/('manifest.json' if verified else 'generation.json'))
    if not metadata:
        raise ValueError('Recorded path metadata is missing.')
    record = _json(root/'evidence/generated_run.json') if verified else metadata
    report = _json(root/('route/report.json' if verified else 'report.json'))
    controller_file = root/('controller.yaml' if verified else 'controller_config.yaml')
    controller_text = controller_file.read_text(encoding='utf-8') if controller_file.exists() else ''
    return settings_from_records(base, root, metadata, record, report, controller_text, verified=verified)


def settings_from_records(base, root, metadata, record, report, controller_text, *, verified=False):
    """Shared reconstruction for library items and run-local effective artifacts."""
    controller = controller_scalars(controller_text)
    tuning = {key: value for key, value in record.get('tuning', {}).items() if key in TUNING_DEFAULTS}
    geometry = report.get('configuration', {})
    tuning.update({key: geometry[key] for key in ('safety_margin', 'localization_margin') if key in geometry})
    tuning.update({key: controller[key] for key in TUNING_DEFAULTS if key in controller})
    tuning.update({key: value for key, value in record.get('runtime_options', {}).items() if key in RUNTIME_OPTIONS})
    legacy = []
    # These switches did not exist in early controllers; their old behavior is known.
    if controller_text:
        for key in RUNTIME_OPTIONS:
            if key not in tuning:
                tuning[key] = TUNING_DEFAULTS[key]
                legacy.append(key)
    validate_tuning(tuning)
    generator = record.get('generator') or report.get('generator') or controller.get('speed_profile_strategy')
    timeouts = dict(record.get('planning_settings', {}))
    if 'search_seconds' not in timeouts and report.get('search_budget_seconds') is not None:
        timeouts['search_seconds'] = report['search_budget_seconds']
    conversion = metadata.get('meters_per_encoder_unit', record.get('meters_per_encoder_unit'))
    if conversion is None and record.get('map_source'):
        from autodrive_roboracer.map_library import describe_source, recorded_map_conversion
        try:
            conversion = recorded_map_conversion(base, describe_source(base, record['map_source']))
        except (OSError, ValueError, KeyError):
            pass  # Inspection still works if an older original source was removed.
    return dict(directory=str(root), verified=verified, name=root.name,
                track_id=metadata.get('track_id'), generator=generator, tuning=tuning,
                map_id=record.get('map_id'), map_sha256=report.get('map_sha256'),
                missing=[key for key in TUNING_DEFAULTS if key not in tuning], legacy_defaults=legacy,
                map_source=record.get('map_source') or ('saved_profiles/'+root.name if verified else ''),
                estimated_lap_s=record.get('estimated_lap_s', report.get('estimated_lap_s')),
                measured_lap_s=metadata.get('best_unity_lap_s') if verified else None,
                meters_per_encoder_unit=conversion,
                planning_settings=timeouts, geometry=geometry, controller_text=controller_text)


def settings_text(settings):
    rows = [settings['name'], 'Track: '+str(settings['track_id']),
            'Generator: '+str(settings['generator'] or 'not recorded')]
    for key, label in [('estimated_lap_s', 'Estimated lap (s)'), ('measured_lap_s', 'Measured best (s)'),
                       ('meters_per_encoder_unit', 'Recorded encoder calibration (m/unit)')]:
        rows.append(label+': '+str(settings.get(key) if settings.get(key) is not None else 'not recorded here'))
    rows += ['', 'GUI safety / speed settings:']
    for key in TUNING_DEFAULTS:
        label = TUNING_LABELS.get(key, key.replace('_', ' '))
        rows.append(label+': '+str(settings['tuning'].get(key, 'not recorded'))+
                    (' (legacy controller behavior)' if key in settings['legacy_defaults'] else ''))
    rows += ['', 'Recorded planning options:', json.dumps(settings['planning_settings'], indent=2),
             '', 'Geometry / solver configuration:', json.dumps(settings['geometry'], indent=2),
             '', 'Effective controller YAML:', settings['controller_text'] or 'Not available.',
             '', 'Use these settings copies recovered GUI fields, generator and map selection.',
             'Unavailable fields keep their current GUI values. Archived files and calibration stay unchanged.',
             'Run saved always uses its archive; edits apply to new generation / mapping.',
             'Regenerating can produce a different curve even with the same settings.']
    return '\n'.join(rows)
