"""Offline delayed vehicle approximation; never imports ROS or sends commands."""
import argparse
from collections import deque
import json
import math
from pathlib import Path

import numpy as np
import yaml

from autodrive_roboracer.geometric_tracker import GeometricTracker
from autodrive_roboracer.mapping_controller import SpeedConfig, SpeedController
from autodrive_roboracer.racing_speed_control import RacingSpeedController
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import PeriodicPath


def run(root, recovery, exit_gain, turn_gain=1., actuator_delay=.07,
        actuator_rate=None, maximum_lateral=None):
    p = yaml.safe_load((root/'controller_config.yaml').read_text())['nmpc_tracker']['ros__parameters']
    with np.load(root/'path.npz', allow_pickle=False) as d:
        path = PeriodicPath(d['control_points'], d['spline_knots'])
    limits = SpeedLimits(maximum=p['maximum_speed'], friction=p['friction'],
        grip_fraction=p['grip_fraction'], lateral_acceleration=p['lateral_acceleration'],
        acceleration=p['acceleration'], deceleration=p['coast_deceleration'],
        steering_rate=p['steering_rate'], steering_rate_fraction=p.get('planning_steering_rate_fraction',1.),
        wheelbase=p['lf']+p['lr'], strategy=p['speed_profile_strategy'])
    route = RacingReference(path, limits)
    c = MPCConfig(**{k:v for k,v in p.items() if k in MPCConfig.__dataclass_fields__})
    tracker = GeometricTracker(route, c, speed_lookahead=p['geometric_speed_lookahead'],
        curvature_feedforward=True, feedforward_preview=p.get('geometric_feedforward_preview',
                                                             c.actuator_delay+c.steering_time_constant),
        trust_speed_profile=True, exit_lookahead_gain=exit_gain)
    loop = SpeedController(SpeedConfig(target_speed=12., speed_ceiling=12.,
        max_throttle=c.maximum_throttle, throttle_rise_rate=c.throttle_rise_rate,
        acceleration=c.acceleration, coast_deceleration=c.coast_deceleration,
        lateral_acceleration=c.lateral_acceleration), continuous=True,
        throttle_fall_rate=p['speed_throttle_fall_rate'], braking_integral_recovery=recovery)
    inverse = p.get('speed_controller') == 'inverse_response'
    if inverse:
        loop = RacingSpeedController(loop.config, maintenance_recovery=recovery,
            limit_corrective_braking=p.get('speed_limit_corrective_braking',False),
            neutral_preview=p.get('speed_neutral_preview',0.))
    rear, yaw, curvature, _ = route.at(0.)
    rear = rear.copy()
    speed, delta, command, throttle = 0., 0., np.zeros(2), 0.
    queue = deque([(0., 0.)]*max(1,round(actuator_delay/.01)))
    progress, rows, crossings = None, [], []
    for step in range(7000):
        t = step*.01
        if step % 5 == 0:
            progress, error, _ = route.project(rear, yaw, progress)
            point, heading, k, target = route.at(progress)
            state = np.r_[rear+c.lr*np.array([math.cos(yaw), math.sin(yaw)]),
                          yaw, speed, 0., speed*math.tan(delta)/limits.wheelbase, delta]
            tracker.submit(state, command, np.array([[*point, heading, target, k]]), 1)
            result = tracker.poll()
            command = np.array(result['command'])
            loop.config.target_speed = command[0]
            speed_options = {}
            if inverse:
                speed_options['trajectory_acceleration'] = route.acceleration_at(progress+speed*.08)
                if p.get('corner_grip_reserve',False):
                    speed_options['lateral_acceleration'] = speed*speed*abs(k)
            throttle, _ = loop.step(speed, 0., 100., .05, trust_target=True, envelope_target=True,
                                     **speed_options)
            rows.append([t, progress, speed, target, error, throttle, result['exit_lookahead_fraction']])
            if error > 1.:
                break
            if progress >= (len(crossings)+1)*route.length:
                crossings.append(t)
                if len(crossings) == 2:
                    break
        queue.append((throttle, command[1]))
        applied_u, applied_delta = queue.popleft()
        force = 274.*(applied_u-.006-.0388*speed)
        bound = 3.5 if force >= 0. else 7.2
        speed = max(0., speed+.01*bound*math.tanh(force/bound))
        change = (1-math.exp(-.01/.03))*(applied_delta-delta)
        delta += change if actuator_rate is None else np.clip(change,-actuator_rate*.01,actuator_rate*.01)
        rate = turn_gain*speed*math.tan(delta)/limits.wheelbase
        if maximum_lateral is not None and speed > .1:
            rate = float(np.clip(rate,-maximum_lateral/speed,maximum_lateral/speed))
        rear += .01*speed*np.array([math.cos(yaw+.005*rate), math.sin(yaw+.005*rate)])
        yaw += .01*rate
    rows = np.asarray(rows)
    tail = rows[rows[:,1] > 10.]
    return dict(braking_recovery=recovery, exit_gain=exit_gain, plant_turn_gain=turn_gain,
        actuator_delay_s=actuator_delay, actuator_rate_rad_s=actuator_rate,
        plant_lateral_limit_m_s2=maximum_lateral,
        completed_laps=len(crossings), rolling_lap_s=crossings[1]-crossings[0] if len(crossings)>1 else None,
        max_error_m=float(max(rows[:,4])), rms_error_m=float(np.sqrt(np.mean(rows[:,4]**2))),
        min_rolling_speed_m_s=float(min(tail[:,2])), peak_speed_m_s=float(max(rows[:,2])),
        exit_extension_fraction=float(np.mean(rows[:,6]>0.)),
        limitation='delayed kinematic and fitted longitudinal approximation; not Unity validation')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    results = [run(args.route, recovery, gain, response) for response in (1., .9)
               for recovery, gain in ((False, 0.), (True, 0.), (True, .5))]
    args.output.write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))
