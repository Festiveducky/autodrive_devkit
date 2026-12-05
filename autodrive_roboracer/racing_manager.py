"""Console lifecycle for the small host GUI. Stop only this launcher's owned session."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess

from autodrive_roboracer.race_presets import list_presets, safe_name, verify
from autodrive_roboracer.planning_settings import validate_tuning, RUNTIME_OPTIONS


BASE = Path('/home/autodrive_devkit/src/autodrive_devkit')
STATE = BASE/'diagnostics/launcher_state.json'


def token(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]
    except (FileNotFoundError, ProcessLookupError):
        return None


def active():
    if not STATE.exists():
        return None
    value = json.loads(STATE.read_text())
    observed = token(value['pid'])
    return value if observed is not None and observed == value['token'] else None


def stop():
    value = active()
    if value:
        os.kill(value['pid'], signal.SIGINT)
        print('Stop requested; propulsion will be released before owned processes shut down.', flush=True)
    else:
        print('No launcher-owned run is active.', flush=True)


def command(mode, track, laps, preset, output, generator='original', mapping_timeout=300.,
            planning_timeout=900., search_seconds=600., progress_interval=10.,
            map_source='', tuning=None, generated_path='', mapping_mode='wall_follow', calibration_speed=3.):
    if generator not in ('original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'):
        raise ValueError('unknown path generator')
    if mapping_mode not in ('wall_follow', 'follow_gap', 'slam_explorer'):
        raise ValueError('unknown mapping controller')
    if laps < 0:
        raise ValueError('laps must be nonnegative')
    runtime_options = {key: tuning[key] for key in RUNTIME_OPTIONS if tuning is not None and key in tuning}
    tuning = validate_tuning(tuning)
    if mode == 'calibrate':
        if calibration_speed not in (3., 4.):
            raise ValueError('Calibration target must be 3 or 4 m/s.')
        return ['python3', '-m', 'autodrive_roboracer.calibration_session', '--ros-args',
                '-p', 'use_sim_time:=true', '-p', 'output_dir:='+str(output),
                '-p', 'target_speed:='+str(float(calibration_speed))]
    if mode == 'run-generated':
        from autodrive_roboracer.generated_replay import command as generated_command
        return generated_command(BASE, generated_path, safe_name(track), output, laps, runtime_options)
    if mode == 'plan':
        return ['python3', '-m', 'autodrive_roboracer.saved_map_planning', '--base', str(BASE),
                '--source', map_source, '--output', str(output), '--generator', generator,
                '--tuning-json', json.dumps(tuning), '--planning-timeout', str(planning_timeout),
                '--search-seconds', str(search_seconds), '--progress-interval', str(progress_interval)]
    if mode == 'map':
        safe_name(track)
        return ['python3', '-c',
                'from autodrive_roboracer.race_session_node import main; main()',
                '--ros-args', '-p', 'output_dir:='+str(output), '-p', 'track_id:='+track,
                '-p', 'race_laps:='+str(laps), '-p', 'pace_mode:=full',
                '-p', 'maximum_pace:='+str(tuning['maximum_speed']),
                '-p', 'initial_pace:='+str(min(2., tuning['maximum_speed'])),
                '-p', 'meters_per_encoder_unit:=0.059', '-p', 'auto_save_best:=true',
                '-p', 'path_generator:='+generator,
                '-p', 'mapping_mode:='+mapping_mode,
                '-p', 'mapping_timeout:='+str(float(mapping_timeout)),
                '-p', 'planning_timeout:='+str(float(planning_timeout)),
                '-p', 'planning_search_seconds:='+str(float(search_seconds)),
                '-p', 'planning_progress_interval:='+str(float(progress_interval))] + [
                    arg for key, value in tuning.items() for arg in ('-p', 'planning_'+key+':='+str(value))]
    safe_name(preset)
    root = BASE/'saved_profiles'/preset
    verify(root)
    return ['bash', str(root/'replay.sh'), '--laps', str(laps), '--output', str(output)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['map', 'run', 'run-generated', 'plan', 'save-map', 'calibrate', 'stop', 'status', 'list'])
    parser.add_argument('--calibration-speed', type=float, choices=(3., 4.), default=3.)
    parser.add_argument('--generated-path', default='')
    parser.add_argument('--map-source', default='')
    parser.add_argument('--tuning-json', default='{}')
    parser.add_argument('--track', default='track_2')
    parser.add_argument('--preset', default='13p26s_20261027')
    parser.add_argument('--laps', type=int, default=3)
    parser.add_argument('--mapping-timeout', type=float, default=300.)
    parser.add_argument('--planning-timeout', type=float, default=900.)
    parser.add_argument('--search-seconds', type=float, default=600.)
    parser.add_argument('--progress-interval', type=float, default=10.)
    parser.add_argument('--mapping-mode', choices=['wall_follow', 'follow_gap', 'slam_explorer'],
                        default='wall_follow')
    parser.add_argument('--generator', choices=['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'],
                        default='original')
    args = parser.parse_args()
    if args.action == 'save-map':
        from autodrive_roboracer.map_library import save_map
        print(json.dumps(save_map(BASE, args.map_source)), flush=True)
        return
    if args.action == 'stop':
        stop()
        return
    if args.action == 'status':
        print(json.dumps(active()))
        return
    if args.action == 'list':
        print(json.dumps(list_presets(BASE/'saved_profiles'), indent=2))
        return
    if active():
        raise RuntimeError('Another launcher run is active; press Stop and wait first.')
    output = BASE/'diagnostics'/('launcher_'+args.action+'_' +
                                 datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
    cmd = command(args.action, args.track, args.laps, args.preset, output, args.generator,
                  args.mapping_timeout, args.planning_timeout, args.search_seconds, args.progress_interval,
                  args.map_source, json.loads(args.tuning_json), args.generated_path, args.mapping_mode, args.calibration_speed)
    STATE.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive ownership file also serializes simultaneous console/GUI requests.
    lock = STATE.with_suffix('.lock')
    try:
        lock.mkdir()
    except FileExistsError:
        raise RuntimeError('Launcher lock exists; another start/build is in progress.')
    child = None
    interrupted = False

    def request_stop(signum, frame):
        nonlocal interrupted
        if interrupted:
            return
        interrupted = True
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        temporary = STATE.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(pid=os.getpid(), token=token(os.getpid()),
                                             mode=args.action, output=str(output))))
        temporary.replace(STATE)
        print(('Generating path from saved map; Unity connection is not required.\n' if args.action == 'plan'
               else 'Calibration: position on a clear straight, select Autonomous, then Connect.\n' if args.action == 'calibrate'
               else 'Starting '+args.action+'. Reset Unity, select Autonomous, then Connect.\n')+
              'Output: '+str(output), flush=True)
        child = subprocess.Popen(cmd, start_new_session=True)
        if interrupted:
            child.send_signal(signal.SIGINT)
        code = child.wait()
        if code and not interrupted:
            raise SystemExit(code)
    finally:
        if child is not None and child.poll() is None:
            if not interrupted:
                child.send_signal(signal.SIGINT)
            child.wait(timeout=60)
        STATE.unlink(missing_ok=True)
        lock.rmdir()


if __name__ == '__main__':
    main()
