"""One invocation: explore, save/validate, plan, localize and progressively race."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Float32, Int32, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
import yaml

from autodrive_roboracer.local_odometry import compose
from autodrive_roboracer.race_workflow import (
    LoopClosure, MappingLapCounter, PaceProgress, PathAcquisition, coasting_handoff,
    planning_stop_status,
)
from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap
from autodrive_roboracer.track_planning import generate
from autodrive_roboracer.lap_time_sqp import controller_seed_scorer
from autodrive_roboracer.planning_diagnostics import run_planner_logged
from autodrive_roboracer.planning_settings import TUNING_DEFAULTS, RUNTIME_OPTIONS, session_vehicle, tune_controller
from autodrive_roboracer.race_records import CleanLapBest
from autodrive_roboracer.mapping_handoff import rear_axle_pose, parking_steering, HandoffBudget


class RaceSession(Node):
    """Own child processes; the bridge and odometry survive the stationary handoff."""

    def __init__(self):
        super().__init__('race_session')
        share = Path(get_package_share_directory('autodrive_roboracer'))
        defaults = dict(output_dir=str(Path.home()/'roboracer_sessions'/str(time.time_ns())),
                        calibration_file=str(share/'config/encoder_calibration.json'),
                        generated_directory='',
                        racing_config=str(share/'config/racing_combined.yaml'),
                        meters_per_encoder_unit=0.,
                        mapping_speed=1.5, mapping_mode='wall_follow', initial_pace=2., maximum_pace=12.,
                        pace_mode='full', race_laps=3, mapping_timeout=300., planning_timeout=900.,
                        planning_search_seconds=600., planning_progress_interval=10.,
                        track_id='new_track', auto_save_best=True, path_generator='original',
                        preset_library='/home/autodrive_devkit/src/autodrive_devkit/saved_profiles')
        defaults.update({'planning_'+key: value for key, value in TUNING_DEFAULTS.items()})
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.options = {key: self.get_parameter(key).value for key in defaults}
        if self.options['path_generator'] not in ('original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'):
            raise ValueError('unknown path generator')
        self.root = Path(self.options['output_dir']).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=False)
        racing = yaml.safe_load(Path(self.options['racing_config']).read_text())
        # Mapping selects a new strategy. Saved replay configs are keyed by
        # the launched node name and must retain their archived strategy.
        if 'nmpc_tracker' in racing:
            tune_controller(racing, {key: self.options['planning_'+key] for key in TUNING_DEFAULTS})
            racing['nmpc_tracker']['ros__parameters']['speed_profile_strategy'] = self.options[
                'path_generator']
        elif 'race_driver' not in racing or 'ros__parameters' not in racing['race_driver']:
            raise ValueError('controller config must contain nmpc_tracker or race_driver parameters')
        effective = self.root/'selected_controller.yaml'
        effective.write_text(yaml.safe_dump(racing))
        self.options['racing_config'] = str(effective)
        vehicle = session_vehicle(self.options)
        controller_values = next(iter(racing.values()))['ros__parameters']
        self.imu_speed_observer = bool(controller_values.get('use_imu_speed_observer', False))
        slack = float(controller_values.get('clearance_slack_max', 0.))
        if not 0 <= slack <= vehicle.localization_margin:
            raise ValueError('clearance slack exceeds the localization allowance')
        self.handoff_body_margin = vehicle.safety_margin+vehicle.localization_margin-slack
        self.events = (self.root/'session.jsonl').open('x')
        self.evaluation = (self.root/'evaluation.jsonl').open('x')
        self.started = time.monotonic()
        self.last_evaluation = -math.inf
        self.share = share
        self.children = {}
        self.generations = {}
        self.driver_service = '/mapping_controller'
        self.values, self.receipts = {}, {}
        self.speed = math.inf
        self.collision_start = None
        self.handoff_grid = None
        self.best_lap = CleanLapBest()
        self.map_receipt = -math.inf
        mapping = yaml.safe_load((share/'config/mapping_controller.yaml').read_text())
        self.mapping_limits = mapping['mapping_controller']['ros__parameters']
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, None, spin_thread=True)
        self.status_pub = self.create_publisher(String, '/race_session/status', 1)
        self.handoff_steering_pub = self.create_publisher(Float32, '/mapping_controller/handoff_steering', 1)
        self.subscriptions_kept = []
        self.subscriptions_kept.append(self.create_subscription(
            OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        for topic, key in [('/local_odometry/status', 'odometry'),
                           ('/mapping_session/status', 'mapping'),
                           ('/map_localization/status', 'localization'),
                           ('/mapping_controller/status', 'mapping_control'),
                           ('/nmpc/status', 'control'),
                           ('/autodrive/roboracer_1/lap_state', 'lap_state')]:
            self.subscriptions_kept.append(self.create_subscription(
                String, topic, lambda m, k=key: self.receive(k, json.loads(m.data)), 1))
        self.subscriptions_kept.append(self.create_subscription(
            Odometry, '/local_odometry/filtered', self.velocity, 1))
        self.subscriptions_kept.append(self.create_subscription(
            Int32, '/autodrive/roboracer_1/collision_count',
            lambda m: self.receive('collisions', m.data), 1))
        self.subscriptions_kept.append(self.create_subscription(
            Int32, '/autodrive/roboracer_1/lap_count',
            lambda m: self.receive('laps', m.data), 1))
        for topic in ('lap_time', 'last_lap_time', 'best_lap_time'):
            self.subscriptions_kept.append(self.create_subscription(
                Float32, '/autodrive/roboracer_1/'+topic,
                lambda m, k=topic+'_s': self.receive(
                    k, float(m.data) if math.isfinite(m.data) else None), 1))
        self.subscriptions_kept.append(self.create_subscription(
            Odometry, '/autodrive/roboracer_1/odom', self.evaluation_truth, 1))
        self.phase = 'starting'
        self.record('starting', options=self.options)

    def receive(self, key, value):
        self.values[key], self.receipts[key] = value, time.monotonic()
        if key in ('control', 'mapping_control') and time.monotonic()-self.last_evaluation >= .2:
            self.last_evaluation = time.monotonic()
            row = dict(self.values, elapsed_s=self.last_evaluation-self.started,
                       control=value, health=self.values.get('odometry', {}),
                       odometry=self.values.get('filtered_odometry', {}))
            try:
                row['map_pose'] = [float(x) for x in self.pose()]
            except Exception:
                pass
            self.evaluation.write(json.dumps(row)+'\n')
            self.evaluation.flush()

    def evaluation_truth(self, msg):
        """Record simulator truth for plots only; no transition or command reads it."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.values['evaluation_ground_truth'] = dict(
            pose=[p.x, p.y, 2*math.atan2(q.z, q.w)], speed=msg.twist.twist.linear.x)

    def velocity(self, msg):
        self.speed = msg.twist.twist.linear.x
        self.receipts['velocity'] = time.monotonic()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.values['filtered_odometry'] = dict(
            pose=[p.x, p.y, 2*math.atan2(q.z, q.w)], speed=self.speed)

    def on_map(self, msg):
        if msg.info.width*msg.info.height != len(msg.data) or msg.info.resolution <= 0:
            return
        data = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin
        yaw = 2*math.atan2(origin.orientation.z, origin.orientation.w)
        self.handoff_grid = TrackMap(
            (data >= 0) & (data < 25), msg.info.resolution,
            (origin.position.x, origin.position.y, yaw), occupied=data > 65)
        self.map_receipt = time.monotonic()

    def handoff_ready(self):
        """Swept-clearance diagnostic; offline planning only requires standstill."""
        if (time.monotonic()-self.map_receipt > 2. or not self.fresh('mapping_control')
                or not self.values['mapping_control'].get('healthy', False)):
            return False
        control = self.values['mapping_control']
        result = coasting_handoff(
            self.handoff_grid, rear_axle_pose(self.pose(), session_vehicle(self.options)),
            max(0., self.speed, control['speed_m_s']),
            control['steering'], session_vehicle(self.options),
            deceleration=self.mapping_limits['coast_deceleration'],
            latency=self.mapping_limits['latency'])
        self.values['handoff'] = result
        return result['valid']

    def prepare_mapping_stop(self):
        """Position locally after one circuit; never drive another mapping lap."""
        self.call('/mapping_controller/prepare_handoff', Trigger, Trigger.Request())
        budget = HandoffBudget(time.monotonic())
        self.record('positioning_for_handoff', maximum_distance_m=3., maximum_seconds=15.,
                    target_speed_m_s=.35)

        def ready_to_coast():
            budget.observe(time.monotonic(), self.speed if self.fresh('velocity') else 0.)
            if (not self.fresh('velocity') or time.monotonic()-self.map_receipt > 2.
                    or not self.fresh('mapping_control')):
                return False
            proposal = parking_steering(self.handoff_grid, self.pose(), session_vehicle(self.options))
            if proposal is not None:
                self.handoff_steering_pub.publish(Float32(data=proposal['steering']))
            return (proposal is not None and abs(self.speed) <= .4
                    and self.handoff_ready())

        try:
            self.wait(ready_to_coast, 16., 'no clear stopping position within handoff limits', .3)
            self.record('clear_stop_selected', positioning_distance_m=budget.distance,
                        footprint=self.values.get('handoff'))
        finally:
            self.call('/mapping_controller/finish', Trigger, Trigger.Request())

    def mapping_stopped(self):
        result = planning_stop_status(
            self.speed, self.values.get('mapping_control'),
            self.fresh('velocity'), self.fresh('mapping_control'))
        self.values['planning_stop'] = result
        return result['valid']

    def record(self, phase, **evidence):
        self.phase = phase
        data = dict(phase=phase, wall_time=time.time(), **evidence)
        text = json.dumps(data, allow_nan=False)
        self.events.write(text+'\n')
        self.events.flush()
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    def fresh(self, key, age=.8):
        return time.monotonic()-self.receipts.get(key, -math.inf) < age

    def pump(self):
        rclpy.spin_once(self, timeout_sec=.05)
        for key, (process, _) in self.children.items():
            if process.poll() is not None:
                raise RuntimeError(f'{key} exited with {process.returncode}; see child log')
        if (self.collision_start is not None
                and self.values.get('collisions', self.collision_start) > self.collision_start):
            raise RuntimeError('collision detected; session disarmed')

    def wait(self, predicate, timeout, description, stable=.0):
        deadline, since = time.monotonic()+timeout, None
        while time.monotonic() < deadline:
            self.pump()
            if predicate():
                since = time.monotonic() if since is None else since
                if time.monotonic()-since >= stable:
                    return
            else:
                since = None
        raise TimeoutError(description)

    def call(self, service, kind, request, timeout=12.):
        client = self.create_client(kind, service)
        try:
            self.wait(client.service_is_ready, timeout, service+' unavailable')
            future = client.call_async(request)
            self.wait(future.done, timeout, service+' timed out')
            reply = future.result()
            if hasattr(reply, 'success') and not reply.success:
                raise RuntimeError(service+': '+reply.message)
            return reply
        finally:
            self.destroy_client(client)

    def enable(self, controller, enabled):
        request = SetBool.Request()
        request.data = enabled
        return self.call(controller+'/enable', SetBool, request)

    def start(self, key, package, executable, node, config=None, parameters=None, remaps=()):
        if key in self.children:
            raise RuntimeError('refusing duplicate child '+key)
        values = {}
        if config:
            source = yaml.safe_load(Path(config).read_text())
            values.update(next(iter(source.values()))['ros__parameters'])
        values.update(parameters or {})
        generation = self.generations.get(key, 0)+1
        self.generations[key] = generation
        stem = key if generation == 1 else f'{key}_{generation}'
        params = self.root/(stem+'_parameters.yaml')
        params.write_text(yaml.safe_dump({node: {'ros__parameters': values}}))
        entry = Path(get_package_prefix(package))/'lib'/package/executable
        command = [str(entry), '--ros-args', '-r', '__node:='+node,
                   '--params-file', str(params)]
        for a, b in remaps:
            command += ['-r', a+':='+b]
        log = (self.root/(stem+'.log')).open('x')
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        self.children[key] = process, log
        (self.root/(key+'.pid')).write_text(str(process.pid)+'\n')

    def stop(self, key):
        process, log = self.children[key]
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            if process.poll() is not None:
                break
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                continue
        if process.poll() is None:
            raise RuntimeError('child would not exit: '+key)
        log.close()
        self.children.pop(key)

    def pose(self):
        def planar(t):
            p, q = t.transform.translation, t.transform.rotation
            return [p.x, p.y, 2*math.atan2(q.z, q.w)]
        return compose(planar(self.tf.lookup_transform('map', 'odom', rclpy.time.Time())),
                       planar(self.tf.lookup_transform('odom', 'roboracer_1', rclpy.time.Time())))

    def run(self):
        if self.options.get('generated_directory'):
            return RaceSession.run_generated(self)
        # Refuse to coexist with another stack; never kill an unrelated launch here.
        existing = set(self.get_node_names()) & {
            'autodrive_bridge', 'local_odometry_node', 'race_driver', 'nmpc_tracker',
            'mapping_controller', 'slam_toolbox', 'map_localization'}
        if existing:
            raise RuntimeError('stop the existing stack before starting: '+str(sorted(existing)))
        conversion = self.options.get('meters_per_encoder_unit', 0.)
        pace_mode = self.options.get('pace_mode', 'progressive')
        if pace_mode not in ('full', 'progressive'):
            raise ValueError('pace_mode must be full or progressive')
        if not math.isfinite(conversion) or not 0 <= conversion < 1:
            raise ValueError('meters_per_encoder_unit must be zero '
                             'or a finite conversion below one')
        for key in (('racing_config',) if conversion else ('calibration_file', 'racing_config')):
            if not Path(self.options[key]).is_file():
                raise ValueError(key+' does not exist')
        pace = PaceProgress(self.options['initial_pace'], self.options['maximum_pace'])
        common = {'use_sim_time': True}
        RaceSession.start_inputs(self, conversion, common)
        self.start('slam', 'slam_toolbox', 'async_slam_toolbox_node', 'slam_toolbox',
                   self.share/'config/slam_mapping.yaml', common)
        self.start('monitor', 'autodrive_roboracer', 'mapping_session_node', 'mapping_session',
                   parameters=dict(common, output_dir=str(self.root/'mapping'), mode='mapping'))
        self.start('driver', 'autodrive_roboracer', 'mapping_controller_node', 'race_driver',
                   self.share/'config/mapping_controller.yaml',
                   dict(common, enabled=False, require_slam=True,
                        target_speed=self.options['mapping_speed'],
                        mapping_mode=self.options.get('mapping_mode', 'wall_follow'),
                        handoff_body_margin=self.handoff_body_margin,
                        output_dir=str(self.root/'mapping')))
        self.record('waiting_for_connection')
        self.wait(lambda: self.fresh('mapping')
                  and self.values['mapping']['tracking_valid']
                  and self.fresh('odometry') and self.values['odometry']['tracking_valid']
                  and self.fresh('velocity') and abs(self.speed) < .1
                  and self.fresh('collisions') and self.fresh('lap_state')
                  and bool(self.values.get('lap_state')),
                  180., 'stationary mapping inputs unavailable', .5)
        self.collision_start = self.values['collisions']
        loop = LoopClosure()
        lap_counter = MappingLapCounter(self.values['lap_state'])
        loop.observe(self.values['filtered_odometry']['pose'])
        self.enable('/mapping_controller', True)
        self.record('mapping', initial_pose=[float(x) for x in self.pose()],
                    starting_lap_count=lap_counter.count)
        closed = False

        def returned():
            nonlocal closed
            if not self.fresh('velocity'):
                return False
            returned_to_start = loop.observe(self.values['filtered_odometry']['pose'])
            crossed = lap_counter.observe(
                self.values.get('lap_state') if self.fresh('lap_state') else None, loop.distance)
            if (returned_to_start or crossed) and not closed:
                closed = True
                self.record('mapping_complete_waiting_for_coast', mapped_distance_m=loop.distance,
                            completion_source='lap_crossing' if crossed else 'odometry_return')
            return closed

        self.wait(returned, self.options['mapping_timeout'],
                  'no completed mapping circuit', .0)
        self.prepare_mapping_stop()
        self.record('coasting_before_planning', mapped_distance_m=loop.distance)
        self.wait(self.mapping_stopped, 15., 'car did not stop with zero throttle before planning', .8)
        self.handoff_ready()  # Retain clearance evidence without authorizing motion.
        self.record('mapping_stopped', speed_m_s=float(self.speed),
                    planning_stop=self.values.get('planning_stop'),
                    footprint_diagnostic=self.values.get('handoff'))
        self.enable('/mapping_controller', False)
        self.stop('driver')  # No second actuator publisher, including disabled publishers.
        initial = [float(x) for x in self.pose()]
        self.call('/mapping_session/save', Trigger, Trigger.Request())
        self.wait(lambda: self.values.get('mapping', {}).get('save_status', '').startswith(
            'saved draft: '), 40., 'map save failed or timed out')
        prefix = self.values['mapping']['save_status'].split('saved draft: ', 1)[1]
        self.record('planning', map_prefix=prefix, initial_pose=initial,
                    clockwise=loop.clockwise, path_generator=self.options['path_generator'])
        # Freeze the SLAM frame before planning; never reset the odometry origin.
        self.stop('monitor')
        self.stop('slam')
        (self.root/'mapping_traversal.json').write_text(json.dumps(loop.points))
        baseline = self.root/'minimum_curvature'
        workspace = Path(self.options.get('preset_library', str(self.root.parent.parent/'saved_profiles'))).parent
        if (self.root/'session.jsonl').exists() and workspace in self.root.parents:
            from autodrive_roboracer.map_library import save_map
            save_map(workspace, str(self.root.relative_to(workspace)))
        generate(prefix+'.yaml', baseline, session_vehicle(self.options), clockwise=loop.clockwise,
                 start=initial[:2], max_seconds=max(1., .25*self.options['planning_timeout']),
                 candidate_score=controller_seed_scorer(self.options['racing_config'],
                                                        self.options['path_generator']))
        # Run the time optimizer once, while stationary. Failures remain stopped.
        command = [str(Path(get_package_prefix('autodrive_roboracer'))/'lib' /
                       'autodrive_roboracer/plan_lap_time'), '--map', prefix+'.yaml',
                   '--baseline-directory', str(baseline), '--controller-config',
                   self.options['racing_config'], '--output', str(self.root/'racing_line'),
                   '--iterations', '30', '--steering-rate-fraction', '1.0',
                   '--generator', self.options['path_generator'], '--search-seconds',
                   str(max(.1, min(self.options.get('planning_search_seconds', 600.),
                                   .75*self.options['planning_timeout']))),
                   '--progress-interval', str(self.options.get('planning_progress_interval', 10.))]
        with (self.root/'planning.log').open('x') as log:
            run_planner_logged(command, log, timeout=self.options['planning_timeout'])
        RaceSession.race_route(self, prefix, initial, pace, pace_mode)

    def run_generated(self):
        from autodrive_roboracer.generated_replay import load_generated, snapshot_generated
        workspace = Path(self.options['preset_library']).parent
        record = load_generated(workspace, self.options['generated_directory'], self.options['track_id'])
        record['runtime_options'] = {key: self.options.get('planning_'+key, record.get('tuning', {}).get(key, TUNING_DEFAULTS[key]))
                                      for key in RUNTIME_OPTIONS}
        existing = set(self.get_node_names()) & {
            'autodrive_bridge', 'local_odometry_node', 'race_driver', 'nmpc_tracker',
            'mapping_controller', 'slam_toolbox', 'map_localization'}
        if existing:
            raise RuntimeError('stop the existing stack before starting: '+str(sorted(existing)))
        snapshot = snapshot_generated(workspace, record, self.root)
        self.record('generated_path_loaded', source=record['directory'], map_id=record['map_id'],
                    path_generator=record['generator'], initial_pose=record['initial_pose'],
                    runtime_options=record['runtime_options'])
        RaceSession.start_inputs(self, record['meters_per_encoder_unit'], {'use_sim_time': True})
        pace = PaceProgress(min(2., record['maximum_speed']), record['maximum_speed'])
        try:
            RaceSession.race_route(self, str(Path(snapshot['map_file']).with_suffix('')),
                                   record['initial_pose'], pace, 'full', exact_profile=True)
        except KeyboardInterrupt:
            if self.phase != 'racing':
                raise
            self.enable('/nmpc', False)
            self.wait(lambda: self.fresh('velocity') and abs(self.speed) < .1,
                      15., 'final generated-path stop timed out', .8)
            self.record('finished', completed_laps=pace.laps, pace=pace.pace, user_stopped=True)

    def start_inputs(self, conversion, common):
        self.start('bridge', 'autodrive_roboracer', 'autodrive_bridge', 'autodrive_bridge',
                   parameters=dict(publish_world_tf=False, publish_wheel_tf=False,
                                   publish_camera_images=False, use_simulator_clock=True,
                                   command_owner='/race_driver'))
        self.start('frontend', 'autodrive_roboracer', 'local_odometry_node', 'local_odometry_node',
                   parameters=dict(common, output_dir=str(self.root/'odometry'),
                                   refine_encoder_scale=False,
                                   allow_partial_geometry=True,
                                   use_imu_speed_observer=getattr(self, 'imu_speed_observer', False),
                                   max_speed=12.,  # Observe overspeed above a low verification pace.
                                   meters_per_encoder_unit=conversion,
                                   encoder_calibration_file=(
                                       '' if conversion else self.options['calibration_file'])))
        ekf_config = self.share/'config/local_odometry_ekf.yaml'
        ekf_parameters = dict(common)
        self.ekf_racing_motion = bool(getattr(self, 'imu_speed_observer', False)
                                      and self.options.get('generated_directory'))
        if self.ekf_racing_motion:
            from autodrive_roboracer.localization_motion import racing_ekf_parameters
            ekf_parameters = racing_ekf_parameters(
                yaml.safe_load(ekf_config.read_text())['local_odometry_ekf']['ros__parameters'])
            ekf_parameters.update(common)
            ekf_config = None
        self.start('ekf', 'robot_localization', 'ekf_node', 'local_odometry_ekf',
                   ekf_config, ekf_parameters,
                   [('odometry/filtered', '/local_odometry/filtered'),
                    ('set_pose', '/local_odometry/set_pose')])

    def race_route(self, prefix, initial, pace, pace_mode, exact_profile=False):
        common = {'use_sim_time': True}
        self.start('localizer', 'autodrive_roboracer', 'map_localization_node', 'map_localization',
                   parameters=dict(common, map_file=prefix+'.yaml', initial_pose=initial,
                                   use_ekf_motion_prior=getattr(self, 'ekf_racing_motion', False),
                                   race_completion_mode=getattr(self, 'ekf_racing_motion', False),
                                   output_dir=str(self.root/'localization')))
        self.start('monitor', 'autodrive_roboracer', 'mapping_session_node', 'mapping_session',
                   parameters=dict(common, output_dir=str(self.root/'localization'),
                                   mode='localization',
                                   localization_health_topic='/map_localization/status'))
        self.values.pop('mapping', None)
        self.receipts.pop('mapping', None)
        self.driver_service = '/nmpc'
        self.start('driver', 'autodrive_roboracer', 'nmpc_tracker_node', 'race_driver',
                   self.options['racing_config'], dict(
                       common, pace=min(.5, pace.pace), enabled=False, map_file=prefix+'.yaml',
                       use_ekf_motion=getattr(self, 'ekf_racing_motion', False),
                       race_completion_mode=getattr(self, 'ekf_racing_motion', False),
                       path_file=str(self.root/'racing_line/path.npz'),
                       output_dir=str(self.root/'racing')))
        self.record('localization_check', initial_pose=initial)
        self.wait(lambda: self.fresh('localization')
                  and self.values['localization'].get('valid', False)
                  and self.fresh('control') and self.values['control'].get('input_ready', False)
                  and (not exact_profile or (self.fresh('collisions') and self.fresh('lap_state')
                       and self.fresh('velocity') and abs(self.speed) < .1)),
                  180. if exact_profile else 30., 'saved-map localization/tracker validation failed', .5)
        if exact_profile:
            self.collision_start = self.values['collisions']
        peak = self.values.get('control', {}).get('unrestricted_profile_peak_m_s')
        if peak is not None and not exact_profile:
            pace.limit_to_profile(peak)
            self.record('pace_limit', maximum_pace=pace.maximum,
                        unrestricted_profile_peak_m_s=peak)
        if pace_mode == 'full':
            if peak is None:
                raise RuntimeError('full-speed mode requires the cached profile peak')
            pace.pace = pace.maximum = (pace.maximum if exact_profile else min(pace.maximum, float(peak)))
            request = SetParameters.Request()
            request.parameters = [Parameter('pace', value=pace.pace).to_parameter_msg()]
            reply = self.call('/race_driver/set_parameters', SetParameters, request)
            if not all(result.successful for result in reply.results):
                raise RuntimeError('full-speed profile update rejected while disabled')
            self.wait(lambda: self.fresh('control')
                      and self.values['control'].get('input_ready', False)
                      and abs(self.values['control'].get('pace_m_s', 0.)-pace.pace) < 1e-6
                      and self.fresh('localization')
                      and self.values['localization'].get('tracking_valid', False),
                      15., 'fresh inputs unavailable after full-profile update', .5)
        self.enable('/nmpc', True)
        if pace_mode == 'progressive':
            capture_pace = min(.5, pace.pace)
            while True:
                self.record('acquiring_path', pace=capture_pace)
                acquisition = PathAcquisition()
                self.wait(lambda: self.fresh('control')
                          and acquisition.observe(self.values['control']), 30.,
                          'low-speed path acquisition failed')
                if capture_pace >= pace.pace:
                    break
                capture_pace = min(pace.pace, capture_pace+.5)
                request = SetParameters.Request()
                request.parameters = [Parameter('pace', value=capture_pace).to_parameter_msg()]
                reply = self.call('/race_driver/set_parameters', SetParameters, request)
                if not all(result.successful for result in reply.results):
                    reasons = '; '.join(result.reason for result in reply.results
                                        if not result.successful)
                    raise RuntimeError('starting pace update rejected: '+reasons)
        self.record('racing', pace=pace.pace, pace_mode=pace_mode)
        while not self.options['race_laps'] or pace.laps < self.options['race_laps']:
            self.pump()
            if not self.fresh('control', 1.5):
                raise RuntimeError('racing status unavailable')
            status = self.values['control']
            if status.get('fault'):
                raise RuntimeError('tracker: '+status['fault'])
            if self.values.get('lap_state') and self.fresh('lap_state'):
                candidate = self.best_lap.observe(self.values['lap_state'], status)
                if candidate:
                    # Tiny metadata only while moving. Archive/code copying waits until close().
                    (self.root/'best_candidate.json').write_text(json.dumps(candidate, indent=2))
                    self.get_logger().info(f"Clean lap candidate: {candidate['lap_s']:.4f} s")
            requested = pace.observe(status)
            if requested and pace_mode == 'progressive':
                req = SetParameters.Request()
                req.parameters = [Parameter('pace', value=requested).to_parameter_msg()]
                reply = self.call('/race_driver/set_parameters', SetParameters, req)
                if all(r.successful for r in reply.results):
                    pace.accepted(requested)
                    self.record('racing', pace=pace.pace, completed_laps=pace.laps)
            if pace_mode == 'progressive' and pace.maximum_validated:
                self.record('maximum_pace_validated', pace=pace.pace,
                            completed_laps=pace.laps)
                break
        self.enable('/nmpc', False)
        self.wait(lambda: self.fresh('velocity') and abs(self.speed) < .1,
                  15., 'final coasting stop timed out', .8)
        self.record('finished', completed_laps=pace.laps, pace=pace.pace)

    def close(self):
        # Disarm while the bridge is alive, then stop only owned children.
        if 'driver' in self.children:
            try:
                self.enable(self.driver_service, False)
                deadline = time.monotonic()+4
                while abs(self.speed) > .1 and time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=.05)
            except Exception:
                pass
        errors = []
        for key in reversed(list(self.children)):
            try:
                self.stop(key)
            except Exception as exc:
                errors.append(key+': '+str(exc))
        self.events.close()
        self.evaluation.close()
        if errors:
            raise RuntimeError('Child cleanup failed: '+'; '.join(errors))


def main(args=None):
    os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = RaceSession()
    try:
        node.run()
    except BaseException as exc:
        node.record('stopped', reason=str(exc) or type(exc).__name__)
        raise
    finally:
        # Repeated Stop clicks must not interrupt child reaping and orphan the
        # bridge's listening socket. SIGKILL remains available for external recovery.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.close()
        if (node.phase == 'finished' and node.options['auto_save_best']
                and (node.root/'best_candidate.json').exists()):
            from autodrive_roboracer.race_presets import save_session_best
            try:
                result = save_session_best(node.root, node.options['preset_library'],
                                           node.options['track_id'])
            except Exception as exc:
                result = dict(saved=False, error=str(exc))
                node.get_logger().error('Best-lap archive failed: '+str(exc))
            (node.root/'autosave_result.json').write_text(json.dumps(result, indent=2))
            node.get_logger().info('Best-lap archive: '+json.dumps(result))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
