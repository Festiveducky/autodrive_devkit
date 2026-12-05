"""Periodic path projection and grip/acceleration-limited speed planning."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree

from autodrive_roboracer.track_planning import arc_samples


@dataclass
class SpeedLimits:
    maximum: float = .6
    friction: float = .6
    grip_fraction: float = .5
    lateral_acceleration: float = .8
    acceleration: float = .6
    deceleration: float = .25
    steering_rate: float = None
    wheelbase: float = .33
    strategy: str = 'original'
    maximum_turn_speed: float = None
    steering_rate_fraction: float = 1.

    def __post_init__(self):
        if self.strategy not in ('original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'):
            raise ValueError('unknown velocity strategy')
        if any(not math.isfinite(v) or v <= 0 for key, v in vars(self).items()
               if v is not None and key != 'strategy'):
            raise ValueError('speed limits must be positive and finite')
        if self.grip_fraction > 1 or self.maximum > 12 or self.steering_rate_fraction > 1:
            raise ValueError('unvalidated pace or grip fraction')


def speed_profile(s, curvature, length, limits):
    """Periodic forward/backward passes reserve longitudinal grip in corners."""
    n = len(s)
    ds = np.diff(np.r_[s, length])
    lateral = min(limits.lateral_acceleration, limits.friction*9.81*limits.grip_fraction)
    v = np.minimum(limits.maximum, np.sqrt(lateral/np.maximum(np.abs(curvature), 1e-6)))
    if limits.maximum_turn_speed is not None:
        # Treat bends of radius <=20 m as turns; straight spline noise must not
        # impose the corner cap on an entire straight. Existing envelopes still
        # enforce grip, braking, and steering rate on both sides of this cap.
        v = np.where(abs(np.asarray(curvature)) >= .05, np.minimum(v, limits.maximum_turn_speed), v)
    if limits.steering_rate is not None:
        # delta=atan(L*kappa), d(delta)/dt=v*d(delta)/ds. Bound both
        # endpoints of every periodic segment before the existing acceleration
        # and braking passes, which can only decrease those speeds further.
        delta = np.arctan(limits.wheelbase*np.asarray(curvature))
        cap = limits.steering_rate*limits.steering_rate_fraction*ds/np.maximum(
            abs(np.roll(delta, -1)-delta), 1e-12)
        v = np.minimum(v, np.minimum(cap, np.roll(cap, 1)))
    grip = limits.friction*9.81*limits.grip_fraction
    if limits.strategy in ('straight_sprint', 'minimum_time', 'nonlinear_ocp'):
        return sprint_envelope(v, ds, curvature, grip, limits)
    for _ in range(2*n):
        old = v.copy()
        for i in range(n):
            j = (i+1) % n
            lateral_force = max(v[i], v[j])**2*max(abs(curvature[i]), abs(curvature[j]))
            remaining = math.sqrt(max(0., grip**2-lateral_force**2))
            v[j] = min(v[j], math.sqrt(v[i]**2+2*min(limits.acceleration, remaining)*ds[i]))
        for i in range(n-1, -1, -1):
            j = (i+1) % n
            lateral_force = max(v[i], v[j])**2*max(abs(curvature[i]), abs(curvature[j]))
            remaining = math.sqrt(max(0., grip**2-lateral_force**2))
            v[i] = min(v[i], math.sqrt(v[j]**2+2*min(limits.deceleration, remaining)*ds[i]))
        if np.max(np.abs(v-old)) < 1e-9:
            break
    return v


def sprint_envelope(caps, ds, curvature, grip, limits):
    """Largest periodic envelope under conservative segment friction circles.

    Solve for the reachable endpoint speed jointly with its remaining grip.
    Evaluating grip at an initially unattainable corner cap can otherwise discard
    acceleration authority which becomes available at the reachable speed.
    Both endpoints use the larger segment curvature, including the lap seam.
    """
    k = np.maximum(abs(curvature), abs(np.roll(curvature, -1)))
    segment_cap = np.sqrt(grip/np.maximum(k, 1e-12))
    v = np.minimum(caps, np.minimum(segment_cap, np.roll(segment_cap, 1)))
    w = v*v

    def reachable(u, distance, bend, acceleration):
        a = 1+(2*distance*bend)**2
        root = (u+2*distance*np.sqrt(np.maximum(0., a*grip**2-(bend*u)**2)))/a
        return np.minimum(u+2*acceleration*distance, np.maximum(u, root))

    for _ in range(2*len(w)):
        old = w.copy()
        forward = reachable(w, ds, k, limits.acceleration)
        w = np.minimum(w, np.roll(forward, 1))
        backward = reachable(np.roll(w, -1), ds, k, limits.deceleration)
        w = np.minimum(w, backward)
        if np.max(abs(w-old)) < 1e-10:
            return np.sqrt(w)
    raise ValueError('sprint velocity envelope did not converge')



class PathProjectionError(ValueError):
    """No nearby route sample satisfies position continuity and heading checks."""


class RacingReference:
    """Original periodic spline plus an arc-length lookup; never use simulator GT."""

    def __init__(self, path, limits):
        self.path = path
        self.s, self.xy, self.heading, self.curvature, self.length = arc_samples(path, .04)
        t = np.linspace(0, path.period, max(4000, len(path.points)*20)+1)
        p = path.spline(t)
        self.lookup_s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        self.lookup_t = t
        self.tree = cKDTree(self.xy)
        self.maximum_curvature = float(np.max(np.abs(self.curvature)))
        self.set_limits(limits)

    def set_limits(self, limits):
        self.limits = limits
        self.velocity = speed_profile(self.s, self.curvature, self.length, limits)
        ds = np.diff(np.r_[self.s, self.length])
        self.acceleration = (np.roll(self.velocity, -1)**2-self.velocity**2)/(2*ds)

    def acceleration_at(self, progress):
        return float(np.interp(progress % self.length, np.r_[self.s, self.length],
                               np.r_[self.acceleration, self.acceleration[0]]))

    def has_preview_obstacle(self, points, progress, stopping_distance, vehicle):
        return bool(len(self.preview_obstacle_points(points, progress, stopping_distance, vehicle)))

    def preview_obstacle_points(self, points, progress, stopping_distance, vehicle):
        """Conservative swept-route tube, with work bounded by LiDAR return count.

        Unlike querying thousands of dense body poses, cost does not grow with
        stopping distance or repeat the loop when braking distance exceeds a lap.
        """
        if not len(points):
            return np.empty((0, 2))
        distance, indices = self.tree.query(points)
        margin = vehicle.safety_margin+.04
        reach = max(vehicle.body_front, vehicle.body_rear)
        curvature = self.maximum_curvature
        bend = .5*curvature*reach**2/max(.1, 1-curvature*vehicle.body_half_width)
        radius = vehicle.body_half_width+margin+bend+.02
        phase = (self.s[indices]-progress) % self.length
        forward = min(self.length, stopping_distance+vehicle.body_front+margin+.02)
        behind = vehicle.body_rear+margin+.02
        mask = ((distance <= radius)
                & ((phase <= forward) | (phase >= self.length-behind)))
        return np.asarray(points)[mask]

    def at(self, s):
        phase = np.mod(s, self.length)
        t = np.interp(phase, self.lookup_s, self.lookup_t)
        points, heading, curvature, _ = self.path.evaluate(t)
        velocity = np.interp(phase, np.r_[self.s, self.length],
                             np.r_[self.velocity, self.velocity[0]])
        return points, heading, curvature, velocity

    def preview_speed(self, progress, speed, response_time):
        """Read the cached envelope ahead; never anticipate an acceleration.

        The backward pass accounts for braking distance. This additional preview
        covers distance travelled before the speed loop/actuator respond. Include
        both endpoints and interior samples, including across the lap seam.
        """
        if not all(math.isfinite(x) for x in (progress, speed, response_time)):
            raise ValueError('nonfinite speed preview')
        if response_time < 0 or response_time > 1:
            raise ValueError('speed preview must be within one second')
        distance = min(self.length, max(0., speed)*response_time)
        phase = np.linspace(progress, progress+distance, max(2, int(distance/.04)+2))
        velocity = np.interp(phase % self.length, np.r_[self.s, self.length],
                             np.r_[self.velocity, self.velocity[0]])
        return float(velocity.min())

    def project(self, xy, yaw, previous=None, forward_limit=1.0):
        if not math.isfinite(forward_limit) or not 1. <= forward_limit <= max(1., min(4., self.length/4)):
            raise ValueError('invalid bounded projection window')
        _, indices = self.tree.query(xy, k=min(24, len(self.xy)))
        best = None
        for i in np.ravel(indices):
            error = math.atan2(math.sin(yaw-self.heading[i]), math.cos(yaw-self.heading[i]))
            if abs(error) > math.pi/2 and not getattr(self, 'race_completion_mode', False):
                continue
            phase = self.s[i]
            if previous is not None:
                delta = (phase-previous+self.length/2) % self.length-self.length/2
                if not -.35 <= delta <= forward_limit and not getattr(self, 'race_completion_mode', False):
                    continue
                phase = previous+delta
            score = np.linalg.norm(self.xy[i]-xy)**2 + .02*error**2
            if best is None or score < best[0]:
                best = (score, float(phase), float(np.linalg.norm(self.xy[i]-xy)), error)
        if best is None:
            raise PathProjectionError('no heading-consistent local path projection')
        return best[1:]

    def horizon(self, progress, count, dt, yaw, starting_speed=None,
                previous_speed_command=None, speed_time_constant=.4,
                input_delay=0., queued_speed_commands=None):
        rows = []
        s = progress
        predicted_speed = None if starting_speed is None else max(0., float(starting_speed))
        command = (predicted_speed if previous_speed_command is None
                   else float(previous_speed_command))
        whole, fraction = int(math.floor(input_delay/dt)), (input_delay/dt) % 1
        queued = (np.full(whole+1, command) if queued_speed_commands is None
                  else np.asarray(queued_speed_commands))
        commands = []
        for k in range(count+1):
            p, heading, curvature, velocity = self.at(s)
            rows.append([*p, float(heading), float(velocity), float(curvature)])
            if predicted_speed is None:
                s += max(.15, float(velocity))*dt
            else:
                # Spatial preview follows reachable longitudinal motion. The
                # velocity objective still requests the full feasible envelope.
                command = min(float(velocity), command+self.limits.acceleration*dt)
                commands.append(command)
                effective = 0.
                for index, weight in ((k-whole, 1-fraction), (k-whole-1, fraction)):
                    effective += weight*(commands[index] if index >= 0 else queued[index])
                error = (effective-predicted_speed)/speed_time_constant
                bound = self.limits.acceleration if error >= 0 else self.limits.deceleration
                acceleration = bound*math.tanh(error/bound)
                next_speed = max(0., predicted_speed+acceleration*dt)
                s += .5*(predicted_speed+next_speed)*dt
                predicted_speed = next_speed
        result = np.asarray(rows)
        result[:, 2] = np.unwrap(result[:, 2])
        result[:, 2] += 2*math.pi*round((yaw-result[0, 2])/(2*math.pi))
        return result
