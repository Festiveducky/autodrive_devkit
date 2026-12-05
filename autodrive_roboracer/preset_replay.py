"""Replay an immutable saved map, curve, speed envelope and controller."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys


def main(root=None):
    ROOT = Path(root).resolve()
    from autodrive_roboracer.race_presets import verify
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify-only', action='store_true')
    parser.add_argument('--laps', type=int, default=3, help='zero keeps racing until Ctrl+C')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.laps < 0:
        parser.error('--laps must be nonnegative')
    count = verify(ROOT)
    manifest = json.loads((ROOT/'manifest.json').read_text())
    print(f"Checksums OK: {count} files; recorded best {manifest['best_unity_lap_s']:.4f} s.",
          flush=True)
    print(f"Saved encoder calibration: {manifest['meters_per_encoder_unit']:.12g} "
          'm/unit (global calibration is not used).', flush=True)
    if args.verify_only:
        return

    # Child ROS entrypoints also inherit this path from replay.sh, so both this
    # supervisor and the driving/localization nodes use the frozen implementation.
    sys.path.insert(0, str(ROOT/'runtime'))
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rcl_interfaces.srv import SetParameters
    from autodrive_roboracer.race_session_node import RaceSession

    output = args.output or ROOT.parents[1]/'diagnostics'/(
        'replay_'+manifest['preset']+'_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    rclpy.init(args=['--ros-args', '-p', 'output_dir:='+str(output), '-p',
                     'racing_config:='+str(ROOT/'controller.yaml'), '-p',
                     'meters_per_encoder_unit:='+str(manifest['meters_per_encoder_unit'])],
               signal_handler_options=SignalHandlerOptions.NO)
    node = RaceSession()
    params = ROOT/'parameters'
    try:
        existing = set(node.get_node_names()) & {
            'autodrive_bridge', 'local_odometry_node', 'race_driver', 'nmpc_tracker',
            'mapping_controller', 'slam_toolbox', 'map_localization'}
        if existing:
            raise RuntimeError('stop the existing stack first: '+str(sorted(existing)))
        node.start('bridge', 'autodrive_roboracer', 'autodrive_bridge', 'autodrive_bridge',
                   params/'bridge_parameters.yaml')
        node.start('frontend', 'autodrive_roboracer', 'local_odometry_node',
                   'local_odometry_node', params/'frontend_parameters.yaml',
                   dict(output_dir=str(output/'odometry')))
        node.start('ekf', 'robot_localization', 'ekf_node', 'local_odometry_ekf',
                   params/'ekf_parameters.yaml', remaps=[
                       ('odometry/filtered', '/local_odometry/filtered'),
                       ('set_pose', '/local_odometry/set_pose')])
        node.start('localizer', 'autodrive_roboracer', 'map_localization_node',
                   'map_localization', params/'localizer_parameters.yaml',
                   dict(map_file=str(ROOT/manifest['map_file']),
                        initial_pose=manifest['initial_pose'],
                        output_dir=str(output/'localization')))
        node.start('monitor', 'autodrive_roboracer', 'mapping_session_node',
                   'mapping_session', params/'monitor_parameters.yaml',
                   dict(output_dir=str(output/'localization')))
        node.driver_service = '/nmpc'
        node.start('driver', 'autodrive_roboracer', 'nmpc_tracker_node', 'race_driver',
                   ROOT/'controller.yaml', dict(
                       enabled=False, pace=.5, map_file=str(ROOT/manifest['map_file']),
                       path_file=str(ROOT/manifest['path_file']), output_dir=str(output/'racing')))
        node.record('waiting_for_connection', preset=manifest['preset'])
        node.wait(lambda: node.fresh('localization')
                  and node.values['localization'].get('tracking_valid', False)
                  and node.fresh('control') and node.values['control'].get('input_ready', False)
                  and node.fresh('velocity') and abs(node.speed) < .1
                  and node.fresh('collisions'), 180., 'stationary replay validation failed', .5)
        peak = manifest['pace_m_s']
        validate_envelope(ROOT, manifest)
        request = SetParameters.Request()
        request.parameters = [Parameter('pace', value=manifest['pace_m_s']).to_parameter_msg()]
        reply = node.call('/race_driver/set_parameters', SetParameters, request)
        if not all(result.successful for result in reply.results):
            raise RuntimeError('saved pace update rejected')
        node.wait(lambda: node.fresh('control')
                  and node.values['control'].get('input_ready', False)
                  and abs(node.values['control'].get('pace_m_s', 0.)-peak) < 1e-6
                  and node.fresh('localization')
                  and node.values['localization'].get('tracking_valid', False),
                  15., 'fresh inputs unavailable after saved-profile update', .5)
        node.collision_start = node.values['collisions']
        node.enable('/nmpc', True)
        node.record('racing', preset=manifest['preset'], pace=peak)
        origin = None
        while True:
            node.pump()
            if not node.fresh('control', 1.5):
                raise RuntimeError('controller status unavailable')
            status = node.values['control']
            if status.get('fault'):
                raise RuntimeError('tracker: '+status['fault'])
            progress = status.get('progress_m')
            if progress is None:
                continue
            if origin is None:
                origin = progress
            if args.laps and progress-origin >= args.laps*status['route_length_m']:
                break
        node.enable('/nmpc', False)
        node.wait(lambda: node.fresh('velocity') and abs(node.speed) < .1,
                  15., 'final coasting stop timed out', .8)
        node.record('finished', route_laps=args.laps)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.record('stopped', reason=str(exc))
        raise
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def validate_envelope(root, manifest):
    import numpy as np
    import yaml
    from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
    from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap, load_validated_path
    values = next(iter(yaml.safe_load((root/'controller.yaml').read_text()).values()))[
        'ros__parameters']
    from autodrive_roboracer.track_geometry import stored_planning_config
    path = load_validated_path(root/manifest['path_file'], TrackMap.load(root/manifest['map_file']),
                               stored_planning_config(root/manifest['path_file']))
    reference = RacingReference(path, SpeedLimits(
        maximum_turn_speed=values.get('maximum_turn_speed'),
        maximum=manifest['pace_m_s'], friction=values['friction'],
        grip_fraction=values['grip_fraction'], lateral_acceleration=values['lateral_acceleration'],
        acceleration=values['acceleration'], deceleration=values['coast_deceleration'],
        steering_rate=values['steering_rate'], wheelbase=values['lf']+values['lr'],
        steering_rate_fraction=values.get('planning_steering_rate_fraction', 1.),
        strategy=values.get('speed_profile_strategy', 'original')))
    with np.load(root/manifest['speed_profile']) as saved:
        if not (np.array_equal(reference.s, saved['s'])
                and np.array_equal(reference.velocity, saved['velocity'])):
            raise RuntimeError('saved velocity envelope does not match; refusing to arm')


if __name__ == '__main__':
    main()
