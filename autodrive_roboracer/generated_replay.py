"""Validate a generated route before starting its first measured run."""
import json
import math
from pathlib import Path
import shutil

import numpy as np
import yaml

from autodrive_roboracer.map_library import describe_source, recorded_map_conversion
from autodrive_roboracer.planning_settings import validate_tuning, TUNING_DEFAULTS, RUNTIME_OPTIONS
from autodrive_roboracer.lap_time_sqp import timed_path
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap, load_validated_path, stored_planning_config


def load_generated(base, directory, track):
    base = Path(base).resolve()
    root = (base/directory).resolve()
    if base/'generated_paths' not in root.parents:
        raise ValueError('Select a path from the generated-path library.')
    record = json.loads((root/'generation.json').read_text())
    if record['track_id'] != track:
        raise ValueError('Generated path belongs to a different track; refresh the selection.')
    item = describe_source(base, record['map_source'])
    if item['map_id'] != record['map_id'] or item['track_id'] != track:
        raise ValueError('Generated path and saved map do not match.')
    controller = yaml.safe_load((root/'controller_config.yaml').read_text())
    p = controller['nmpc_tracker']['ros__parameters']
    if p.get('speed_profile_strategy', 'original') != record['generator']:
        raise ValueError('Generated controller strategy differs from its recorded generator.')
    grid = TrackMap.load(item['map_file'])
    vehicle = stored_planning_config(root/'path.npz')
    physical = PlanningConfig()
    if any(not math.isclose(getattr(vehicle, key), getattr(physical, key), abs_tol=1e-9)
           for key in ('body_front', 'body_rear', 'body_half_width', 'wheelbase')):
        raise ValueError('Generated path was validated for a different physical vehicle.')
    path = load_validated_path(root/'path.npz', grid, vehicle)
    if abs(p['lf']+p['lr']-vehicle.wheelbase) > 1e-6:
        raise ValueError('Generated controller and vehicle geometry disagree.')
    if p['steering_limit'] > vehicle.max_steering_angle+1e-9:
        raise ValueError('Generated controller exceeds the validated steering authority.')
    limits = SpeedLimits(maximum=p['maximum_speed'], friction=p['friction'], grip_fraction=p['grip_fraction'],
                         lateral_acceleration=p['lateral_acceleration'], acceleration=p['acceleration'],
                         deceleration=p['coast_deceleration'], steering_rate=p['steering_rate'],
                         steering_rate_fraction=p.get('planning_steering_rate_fraction', 1.),
                         maximum_turn_speed=p.get('maximum_turn_speed'), wheelbase=vehicle.wheelbase,
                         strategy=record['generator'])
    _, samples = timed_path(path, limits)
    with np.load(root/'speed_profile.npz', allow_pickle=False) as saved:
        # Offline planning may run on Windows while replay runs in Linux ROS.
        # Permit only floating-point roundoff, never a changed speed envelope.
        if (str(saved['map_sha256']) != grid.source_hash
                or saved['s'].shape != samples[0].shape
                or saved['velocity'].shape != samples[4].shape
                or not np.allclose(saved['s'], samples[0], rtol=0., atol=1e-10)
                or not np.allclose(saved['velocity'], samples[4], rtol=0., atol=1e-10)):
            raise ValueError('Generated speed profile no longer matches its map, path and controller.')
    tuning = validate_tuning(record['tuning'])
    if (vehicle.safety_margin != tuning['safety_margin']
            or vehicle.localization_margin != tuning['localization_margin']
            or any(p.get(key, TUNING_DEFAULTS.get(key)) != value
                   for key, value in tuning.items() if key not in ('safety_margin', 'localization_margin'))):
        raise ValueError('Generated tuning metadata does not match its validated artifacts.')
    conversion = recorded_map_conversion(base, item)
    if not math.isfinite(conversion) or not 0 < conversion < 1:
        raise ValueError('Saved map has no valid wheel conversion.')
    return dict(record, directory=str(root), map_file=item['map_file'],
                initial_pose=item['initial_pose'], meters_per_encoder_unit=conversion,
                maximum_speed=p['maximum_speed'], tuning=tuning)


def snapshot_generated(base, record, run):
    """Bind this run to independent map/route copies before any actuator is started."""
    root, run = Path(record['directory']), Path(run)
    mapping = run/'mapping'
    mapping.mkdir()
    map_file = Path(record['map_file'])
    metadata = yaml.safe_load(map_file.read_text())
    image = Path(metadata['image'])
    if image.is_absolute() or '..' in image.parts:
        raise ValueError('Saved map image must have a relative filename.')
    shutil.copy2(map_file, mapping/map_file.name)
    (mapping/image).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(map_file.parent/image, mapping/image)
    shutil.copytree(root, run/'racing_line')
    snapshot = dict(record, map_file=str(mapping/map_file.name), route=str(run/'racing_line'))
    (run/'generated_run.json').write_text(json.dumps(snapshot, indent=2)+'\n')
    return snapshot


def command(base, directory, track, output, laps, runtime_options=None):
    record = load_generated(base, directory, track)
    args = ['python3', '-c', 'from autodrive_roboracer.race_session_node import main; main()',
            '--ros-args', '-p', 'output_dir:='+str(output), '-p', 'track_id:='+track,
            '-p', 'generated_directory:='+record['directory'], '-p',
            'racing_config:='+str(Path(record['directory'])/'controller_config.yaml'),
            '-p', 'path_generator:='+record['generator'], '-p', 'race_laps:='+str(laps),
            '-p', 'maximum_pace:='+str(record['maximum_speed']), '-p',
            'initial_pace:='+str(min(2., record['maximum_speed'])), '-p', 'pace_mode:=full',
            '-p', 'meters_per_encoder_unit:='+str(record['meters_per_encoder_unit']),
            '-p', 'auto_save_best:=true']
    tuning = dict(record['tuning'])
    tuning.update({key: value for key, value in (runtime_options or {}).items() if key in RUNTIME_OPTIONS})
    tuning = validate_tuning(tuning)
    for key, value in tuning.items():
        args.extend(['-p', 'planning_'+key+':='+str(value)])
    return args
