"""Bring a timestamped rear-axle map pose to now using measured motion inputs."""

import math

import numpy as np

from autodrive_roboracer.nonlinear_mpc import actuator_angle_at


def propagate_map_pose(pose, stamp, now, wheel_samples, steering_samples, commands, config,
                       maximum_pose_age=None, measurement_time_limit=None, yaw_samples=None):
    """Preserve one map pose's time/frame; never compose it with a revised EKF pose.

    Wheel speed and applied steering describe the short inter-scan motion. Unknown
    wheel units must already have been calibrated by the sensor-only frontend.
    An available gyro overrides kinematic yaw rate: steering angle alone cannot
    describe the achieved turn under tire slip. Missing gyro intervals retain the
    bounded kinematic fallback; this still does not estimate lateral tire slip.
    """
    result = np.asarray(pose, dtype=float).copy()
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError('invalid global pose')
    pose_limit = config.sensor_timeout if maximum_pose_age is None else maximum_pose_age
    if not 0 < pose_limit <= 1. or not 0 <= now-stamp <= pose_limit:
        raise ValueError('stale/reversed matched map pose')
    if not wheel_samples.samples or now-wheel_samples.samples[-1][0] > config.sensor_timeout:
        raise ValueError('stale wheel velocity')
    measurement_limit = now if measurement_time_limit is None else measurement_time_limit
    if not math.isfinite(measurement_limit) or measurement_limit < now:
        raise ValueError('invalid causal measurement time limit')
    for buffer in (wheel_samples, steering_samples):
        if buffer.samples and buffer.samples[-1][0] > measurement_limit+.005:
            raise ValueError('motion measurement is stamped in the future')
        values = list(buffer.samples)
        if any(b[0]-a[0] > config.sensor_timeout and a[0] < now and b[0] > stamp
               for a, b in zip(values, values[1:])):
            raise ValueError('motion history gap crosses map-pose propagation')
    current = stamp
    # A packet can arrive before its /clock update. Retain it in the subscriber,
    # but use only gyro samples whose physical time is available to this query.
    if yaw_samples is not None:
        from autodrive_roboracer.local_odometry import TimedBuffer
        causal = TimedBuffer(maxlen=len(yaw_samples.samples)+1)
        for t, value in yaw_samples.samples:
            if t <= measurement_limit+.005:
                causal.add(t, value)
        yaw_samples = causal
    gyro_ok = (yaw_samples is not None and bool(yaw_samples.samples)
               and now-yaw_samples.samples[-1][0] <= .12
               and all(b[0]-a[0] <= .15 or a[0] >= now or b[0] <= stamp
                       for a, b in zip(yaw_samples.samples, list(yaw_samples.samples)[1:])))

    def yaw_rate(t, velocity, angle):
        if gyro_ok:
            measured = yaw_samples.at(t, extrapolation=.12)
            if measured is not None:
                return float(measured)
        return velocity*math.tan(angle)/(config.lf+config.lr)

    while current < now-1e-9:
        h = min(.01, now-current)
        middle = current+h/2
        speed = wheel_samples.at(middle, extrapolation=config.sensor_timeout)
        delta = actuator_angle_at(middle, steering_samples, commands, config)
        if speed is None or delta is None:
            raise ValueError('motion history missing at map-pose time')
        speed = max(0., float(speed))
        rate = yaw_rate(middle, speed, delta)
        result[:2] += h*speed*np.array([math.cos(result[2]+h*rate/2),
                                       math.sin(result[2]+h*rate/2)])
        result[2] += h*rate
        current += h
    speed = wheel_samples.at(now, extrapolation=config.sensor_timeout)
    delta = actuator_angle_at(now, steering_samples, commands, config)
    if speed is None or delta is None:
        raise ValueError('current motion input unavailable')
    speed = max(0., float(speed))
    rate = yaw_rate(now, speed, delta)
    return result, speed, rate, delta
