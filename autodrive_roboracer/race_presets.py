"""Immutable, checksummed map/path/controller snapshots and a small local library."""

from datetime import datetime, timezone
import gzip
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import uuid


def safe_name(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', value):
        raise ValueError('Use a track name containing letters, numbers, - or _ (up to 80).')
    return value


def seal(root):
    root = Path(root)
    lines = []
    for path in sorted(root.rglob('*')):
        if path.is_file() and path.name != 'SHA256SUMS' and '__pycache__' not in path.parts:
            lines.append(hashlib.sha256(path.read_bytes()).hexdigest()+'  ' +
                         path.relative_to(root).as_posix())
    (root/'SHA256SUMS').write_text('\n'.join(lines)+'\n', encoding='utf-8')


def verify(root):
    root = Path(root).resolve()
    count = 0
    for line in (root/'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        expected, name = line.split('  ', 1)
        path = (root/name).resolve()
        if root not in path.parents or path.is_symlink():
            raise ValueError('checksum path outside preset')
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('checksum mismatch: '+name)
        count += 1
    if not count:
        raise ValueError('empty checksum manifest')
    return count


def list_presets(library):
    result = []
    for path in sorted(Path(library).glob('*/manifest.json')):
        if path.parent.name.startswith('.'):
            continue
        data = json.loads(path.read_text(encoding='utf-8'))
        result.append(dict(data, directory=str(path.parent), id=path.parent.name))
    return result


def best_for_track(library, track):
    rows = [p for p in list_presets(library) if p.get('track_id') == track]
    return min(rows, key=lambda p: p['best_unity_lap_s']) if rows else None


def manage_saved_path(library, preset, *, track=None, delete=False, lock=None):
    """Reassign one verified archive or remove it to a recoverable local trash.

    IDs and driving assets stay unchanged. Share the launcher's ownership lock so
    an archive cannot be edited while a launcher run is using or saving it.
    """
    library = Path(library).resolve()
    safe_name(preset)
    if (track is None and not delete) or (track is not None and delete):
        raise ValueError('Choose either a destination track or delete')
    if track is not None:
        safe_name(track)
    root = library/preset
    if root.is_symlink() or root.resolve() != root or root.parent != library:
        raise ValueError('saved path must be a direct library directory')
    lock = Path(lock) if lock is not None else library.parent/'diagnostics/launcher_state.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    try:
        lock.mkdir()
    except FileExistsError:
        raise RuntimeError('Stop the active run and wait for it to finish before editing saved paths.')
    try:
        # The build wrapper only removes empty stale launcher locks. Keep this
        # one nonempty until the edit finishes, including when no Docker PID exists.
        (lock/'library_edit').write_text(str(os.getpid()))
        verify(root)
        manifest_file = root/'manifest.json'
        original = manifest_file.read_bytes()
        manifest = json.loads(original)
        previous = manifest['track_id']
        if delete:
            trash = library/'.deleted'
            if trash.resolve() != trash:
                raise ValueError('saved-path trash must stay inside the library')
            trash.mkdir(exist_ok=True)
            destination = trash/(preset+'_'+uuid.uuid4().hex)
            if destination.resolve().parent != trash:
                raise ValueError('invalid saved-path trash destination')
            root.rename(destination)
            return dict(action='deleted', preset=preset, track=previous, trash=str(destination))
        if previous == track:
            return dict(action='unchanged', preset=preset, track=track)
        manifest['track_id'] = track
        manifest.setdefault('notes', []).append(f'Reassigned from track {previous} to {track}.')
        updated = (json.dumps(manifest, indent=2)+'\n').encode('utf-8')
        checksum_file = root/'SHA256SUMS'
        checksum_before = checksum_file.read_bytes()
        lines = checksum_before.decode('utf-8').splitlines()
        matching = [i for i, line in enumerate(lines) if line.split('  ', 1)[1] == 'manifest.json']
        if len(matching) != 1:
            raise ValueError('archive must contain exactly one manifest checksum')
        lines[matching[0]] = hashlib.sha256(updated).hexdigest()+'  manifest.json'

        def atomic_write(file, data):
            temporary = file.with_name('.'+file.name+'.'+uuid.uuid4().hex+'.tmp')
            try:
                temporary.write_bytes(data)
                temporary.replace(file)
            finally:
                temporary.unlink(missing_ok=True)

        try:
            atomic_write(manifest_file, updated)
            atomic_write(checksum_file, ('\n'.join(lines)+'\n').encode('utf-8'))
            verify(root)
        except Exception:
            atomic_write(manifest_file, original)
            atomic_write(checksum_file, checksum_before)
            raise
        return dict(action='moved', preset=preset, previous_track=previous, track=track)
    finally:
        (lock/'library_edit').unlink(missing_ok=True)
        lock.rmdir()


def freeze(library, track, source, map_file, route, controller, parameters,
           initial_pose, pace, conversion, lap_s, evidence=(), name=None, notes=()):
    """Call only after disarming/stopping; stage then rename, never overwrite a record."""
    import numpy as np
    import yaml
    from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
    from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap, load_validated_path

    library, source, route = Path(library), Path(source), Path(route)
    conversion = float(conversion)
    if not math.isfinite(conversion) or not 0 < conversion < 1:
        raise ValueError('Invalid recorded encoder calibration')
    track = safe_name(track)
    library.mkdir(parents=True, exist_ok=True)
    name = safe_name(name or (track+'_'+format(lap_s, '.4f').replace('.', 'p')+'s_' +
                              datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')))
    final = library/name
    if final.exists():
        raise FileExistsError(final)
    staging = library/('.staging_'+uuid.uuid4().hex)
    staging.mkdir()
    # Leave an interrupted staging directory for diagnosis; it is never listed as runnable.
    for folder in ('map', 'route', 'parameters', 'evidence', 'runtime'):
        (staging/folder).mkdir()
    map_file = Path(map_file)
    meta = yaml.safe_load(map_file.read_text())
    image = Path(meta['image'])
    if image.is_absolute() or '..' in image.parts:
        raise ValueError('Map must use its original relative image filename')
    shutil.copy2(map_file, staging/'map'/map_file.name)
    (staging/'map'/image).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(map_file.parent/image, staging/'map'/image)
    for suffix in ('.data', '.posegraph', '.manifest.json'):
        original = map_file.with_suffix(suffix)
        if original.exists():
            if suffix == '.manifest.json':
                shutil.copy2(original, staging/'map'/original.name)
            else:
                with original.open('rb') as src, gzip.open(
                        staging/'map'/(original.name+'.gz'), 'wb') as dst:
                    shutil.copyfileobj(src, dst)
    for filename in ('path.npz', 'corridor.npz', 'path.csv', 'report.json'):
        if (route/filename).exists():
            shutil.copy2(route/filename, staging/'route'/filename)
    shutil.copy2(controller, staging/'controller.yaml')
    config = yaml.safe_load(Path(controller).read_text())
    values = next(iter(config.values()))['ros__parameters']
    values.update(enabled=False, pace=float(pace))
    (staging/'controller.yaml').write_text(yaml.safe_dump(config))
    for key, filename in parameters.items():
        shutil.copy2(filename, staging/'parameters'/(key+'_parameters.yaml'))
    # Enforce this at the snapshot boundary too, including callers other than
    # save_session_best. Replays must never restore tomorrow's global scale.
    frontend_file = staging/'parameters/frontend_parameters.yaml'
    frontend = yaml.safe_load(frontend_file.read_text())
    next(iter(frontend.values()))['ros__parameters'].update(
        meters_per_encoder_unit=conversion, encoder_calibration_file='',
        refine_encoder_scale=False)
    frontend_file.write_text(yaml.safe_dump(frontend))
    (staging/'encoder_calibration.json').write_text(json.dumps(dict(
        schema_version=1, meters_per_encoder_unit=conversion,
        source='recorded effective frontend calibration', frozen=True), indent=2)+'\n')
    for filename in evidence:
        if Path(filename).is_file():
            shutil.copy2(filename, staging/'evidence'/Path(filename).name)
    package = Path(__file__).parent
    shutil.copytree(package, staging/'runtime'/'autodrive_roboracer',
                    ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    # Exact velocity envelope, validated against the copied map and copied curve.
    grid = TrackMap.load(staging/'map'/map_file.name)
    from autodrive_roboracer.track_geometry import stored_planning_config
    path = load_validated_path(staging/'route/path.npz', grid,
                               stored_planning_config(staging/'route/path.npz'))
    limits = SpeedLimits(maximum=float(pace), friction=values['friction'],
                         grip_fraction=values['grip_fraction'],
                         lateral_acceleration=values['lateral_acceleration'],
                         acceleration=values['acceleration'],
                         deceleration=values['coast_deceleration'],
                         steering_rate=values['steering_rate'],
                         steering_rate_fraction=values.get('planning_steering_rate_fraction', 1.),
                         maximum_turn_speed=values.get('maximum_turn_speed'),
                         wheelbase=values['lf']+values['lr'],
                         strategy=values.get('speed_profile_strategy', 'original'))
    reference = RacingReference(path, limits)
    np.savez_compressed(staging/'route/speed_profile.npz', s=reference.s,
                        velocity=reference.velocity, curvature=reference.curvature,
                        length=reference.length)
    manifest = dict(schema_version=1, preset=name, track_id=track, frozen=True,
                    map_file='map/'+map_file.name, path_file='route/path.npz',
                    speed_profile='route/speed_profile.npz', initial_pose=list(initial_pose),
                    pace_m_s=float(pace), meters_per_encoder_unit=float(conversion),
                    encoder_calibration_file='encoder_calibration.json',
                    best_unity_lap_s=float(lap_s), collisions=0,
                    source_recording=str(source), notes=list(notes),
                    code_origin='Python runtime frozen when this archive was created')
    manifest['python'] = platform.python_version()
    manifest['ros_distro'] = os.environ.get('ROS_DISTRO', 'unknown')
    manifest['versions'] = {}
    for package_name in ('numpy', 'scipy', 'osqp', 'casadi', 'rclpy', 'PyYAML',
                         'python-socketio', 'gevent'):
        try:
            manifest['versions'][package_name] = importlib.metadata.version(package_name)
        except importlib.metadata.PackageNotFoundError:
            manifest['versions'][package_name] = 'unknown'
    (staging/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    (staging/'replay.py').write_text(
        'from pathlib import Path\nimport sys\n'
        'root = Path(__file__).resolve().parent\n'
        'sys.path.insert(0, str(root/"runtime"))\n'
        'from autodrive_roboracer.preset_replay import main\nmain(root=root)\n')
    (staging/'replay.sh').write_text(
        '#!/usr/bin/env bash\nset -eo pipefail\n'
        'snapshot="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"\n'
        'source /opt/ros/humble/setup.bash\n'
        'source "${RACING_SETUP:-/tmp/mapping_ws/install/setup.bash}"\n'
        'export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1\n'
        'export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$snapshot/runtime:$PYTHONPATH"\n'
        'exec python3 "$snapshot/replay.py" "$@"\n')
    (staging/'README.md').write_text(
        f'# {name}\n\nRecorded best: {lap_s:.4f} s. Track: {track}.\n\n'
        'Use racing_gui.py Run saved, or bash replay.sh --laps 3 inside the container.\n'
        'Reset Unity to the SAME track start, select Autonomous, then Connect.\n'
        'controller.yaml contains the effective replay settings. No replanning occurs.\n\n' +
        '\n'.join(notes)+'\n')
    seal(staging)
    verify(staging)
    staging.rename(final)
    return final


def save_session_best(run, library, track):
    """Promote a completed clean candidate only if faster for the selected track."""
    run = Path(run)
    candidate = json.loads((run/'best_candidate.json').read_text())
    previous = best_for_track(library, track)
    if previous and previous['best_unity_lap_s'] <= candidate['lap_s']:
        return dict(saved=False, reason='existing best is faster', best=previous['preset'])
    events = [json.loads(line) for line in (run/'session.jsonl').read_text().splitlines()]
    if events[-1]['phase'] != 'finished':
        raise ValueError('Only a normally finished session can be promoted')
    generated = run/'generated_run.json'
    if generated.exists():
        record = json.loads(generated.read_text())
        if record['track_id'] != track:
            raise ValueError('Generated run track does not match the archive track')
        map_file, initial_pose = record['map_file'], record['initial_pose']
    else:
        planning = next(e for e in events if e['phase'] == 'planning')
        start = next(e for e in events if e['phase'] == 'mapping')
        map_file, initial_pose = planning['map_prefix']+'.yaml', start['initial_pose']
    import yaml
    frontend = yaml.safe_load((run/'frontend_parameters.yaml').read_text())
    conversion = next(iter(frontend.values()))['ros__parameters']['meters_per_encoder_unit']
    recorded_calibration = run/'odometry/encoder_calibration.json'
    if recorded_calibration.exists():
        # The frontend writes its actual effective value here. A configured
        # file may have changed since the run, or mapping may have refined it.
        conversion = json.loads(recorded_calibration.read_text())['meters_per_encoder_unit']
    elif conversion <= 0:
        calibration = next(iter(frontend.values()))['ros__parameters']['encoder_calibration_file']
        conversion = json.loads(Path(calibration).read_text())['meters_per_encoder_unit']
        if not 0 < conversion < 1:
            raise ValueError('Invalid wheel conversion in '+calibration)
    parameters = {}
    for key in ('bridge', 'frontend', 'ekf', 'localizer', 'monitor'):
        files = sorted(run.glob(key+'*_parameters.yaml'), key=lambda p: p.stat().st_mtime_ns)
        parameters[key] = files[-1]
    # Replay must not depend on an external calibration file which can later change.
    frontend_values = next(iter(frontend.values()))['ros__parameters']
    frontend_values.update(meters_per_encoder_unit=conversion, encoder_calibration_file='',
                           refine_encoder_scale=False)
    effective_frontend = run/'archived_frontend_parameters.yaml'
    effective_frontend.write_text(yaml.safe_dump(frontend))
    parameters['frontend'] = effective_frontend
    drivers = sorted(run.glob('driver*_parameters.yaml'), key=lambda p: p.stat().st_mtime_ns)
    if (run/'slam_parameters.yaml').exists():
        parameters['slam'] = run/'slam_parameters.yaml'
    if not generated.exists():
        parameters['mapping_driver'] = drivers[0]
    final = freeze(library, track, run, map_file, run/'racing_line',
                   drivers[-1], parameters, initial_pose, candidate['pace_m_s'],
                   conversion, candidate['lap_s'],
                   evidence=[run/'session.jsonl', run/'evaluation.jsonl',
                             run/'best_candidate.json', run/'generated_run.json'])
    return dict(saved=True, preset=str(final), lap_s=candidate['lap_s'])
