"""Shared host GUI, offline planner and controller tuning values."""
import math


TUNING_DEFAULTS = dict(safety_margin=.06, localization_margin=.10, maximum_speed=12., maximum_turn_speed=12.,
                       lateral_acceleration=6., friction=1., grip_fraction=.95,
                       acceleration=2., coast_deceleration=1.5, steering_rate=1.,
                       trust_speed_profile=False, lidar_obstacle_guard=True)
RUNTIME_OPTIONS = ('trust_speed_profile', 'lidar_obstacle_guard')
TUNING_LABELS = dict(safety_margin='Wall safety margin (m)',
                     localization_margin='Localization margin (m)', maximum_speed='Max speed (m/s)',
                     maximum_turn_speed='Turn speed cap (m/s)',
                     lateral_acceleration='Cornering accel (m/s²)', friction='Friction coefficient',
                     grip_fraction='Grip fraction', acceleration='Acceleration (m/s²)',
                     coast_deceleration='Braking / coast (m/s²)', steering_rate='Steering rate (rad/s)')


def validate_tuning(values=None):
    values = values or {}
    if set(values)-set(TUNING_DEFAULTS):
        raise ValueError('Unknown tuning settings: '+', '.join(set(values)-set(TUNING_DEFAULTS)))
    result = {}
    for key, default in TUNING_DEFAULTS.items():
        value = values.get(key, default)
        if isinstance(default, bool):
            if not isinstance(value, bool):
                raise ValueError(key+' must be true or false.')
            result[key] = value
        else:
            result[key] = float(value)
    if any(not math.isfinite(value) or value <= 0 for key, value in result.items() if key not in RUNTIME_OPTIONS):
        raise ValueError('Safety and speed settings must be positive finite numbers.')
    if result['grip_fraction'] > 1:
        raise ValueError('Grip fraction must be at most 1.')
    if result['maximum_speed'] > 12 or result['maximum_turn_speed'] > 12:
        raise ValueError('Speed caps must be at most the existing 12 m/s limit.')
    return result


def planning_vehicle(values=None):
    from autodrive_roboracer.track_geometry import PlanningConfig
    tuning = validate_tuning(values)
    return PlanningConfig(safety_margin=tuning['safety_margin'],
                          localization_margin=tuning['localization_margin'])


def session_vehicle(options):
    return planning_vehicle({key: options.get('planning_'+key, value)
                             for key, value in TUNING_DEFAULTS.items()})


def tune_controller(controller, tuning):
    tuning = validate_tuning(tuning)
    p = controller['nmpc_tracker']['ros__parameters']
    p.update({key: value for key, value in tuning.items()
              if key not in ('safety_margin', 'localization_margin')})
    p['clearance_slack_max'] = min(p.get('clearance_slack_max', .08), tuning['localization_margin'])
    return controller
