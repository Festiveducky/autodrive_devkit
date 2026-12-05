"""Continuous EKF motion for map matching, without EKF pose-revision jumps."""
import copy
import math
import numpy as np
from autodrive_roboracer.local_odometry import TimedBuffer, compose


def racing_ekf_parameters(original):
    parameters = copy.deepcopy(original)
    # Integrating scan odometry is not a second independent position sensor.
    # Fuse corrected forward motion and gyro locally; map ICP owns map correction.
    for key in list(parameters):
        if key.startswith('odom0'):
            del parameters[key]
    parameters.update(frequency=50., smooth_lagged_data=False,
                      twist0='/local_odometry/longitudinal_twist')
    noise = list(parameters['process_noise_covariance'])
    noise[6*15+6] = .5
    parameters['process_noise_covariance'] = noise
    return parameters


def twist_delta(velocity, dt):
    vx, vy, yaw = velocity
    angle = yaw*dt
    a = dt if abs(angle) < 1e-9 else math.sin(angle)/yaw
    b = 0. if abs(angle) < 1e-9 else (1-math.cos(angle))/yaw
    return np.array([a*vx-b*vy, b*vx+a*vy, angle])


class EKFMotionPrior:
    """Integrate filtered TWISTS only, never differences of revised EKF poses."""
    def __init__(self):
        self.history = TimedBuffer()
        self.pose = np.zeros(3)
        self.last = None

    def observe(self, stamp, velocity):
        velocity = np.asarray(velocity, dtype=float)
        if (velocity.shape != (3,) or not np.isfinite(velocity).all()
                or not math.isfinite(stamp) or abs(velocity[0]) > 12.
                or abs(velocity[1]) > 3. or abs(velocity[2]) > 6.):
            return False
        if self.last is not None:
            previous, old = self.last
            dt = stamp-previous
            if dt <= 0:
                return False
            if dt > .15:
                self.history = TimedBuffer()  # Never interpolate across a gap.
            else:
                self.pose = compose(self.pose, twist_delta(.5*(old+velocity), dt))
        self.last = stamp, velocity
        self.history.add(stamp, self.pose)
        return True

    def at(self, stamp):
        pose = self.history.at(stamp, extrapolation=0.)
        if pose is not None:
            return pose
        if self.last is None:
            return None
        previous, velocity = self.last
        if 0 <= stamp-previous <= .06:
            return compose(self.pose, twist_delta(velocity, stamp-previous))
        return None
