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

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('speed limits must be positive and finite')
        if self.grip_fraction > 1 or self.maximum > 2:
            raise ValueError('unvalidated pace or grip fraction')


def speed_profile(s, curvature, length, limits):
    """Periodic forward/backward passes reserve longitudinal grip in corners."""
    n = len(s)
    ds = np.diff(np.r_[s, length])
    lateral = min(limits.lateral_acceleration, limits.friction*9.81*limits.grip_fraction)
    v = np.minimum(limits.maximum, np.sqrt(lateral/np.maximum(np.abs(curvature), 1e-6)))
    grip = limits.friction*9.81*limits.grip_fraction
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
        self.set_limits(limits)

    def set_limits(self, limits):
        self.limits = limits
        self.velocity = speed_profile(self.s, self.curvature, self.length, limits)

    def at(self, s):
        phase = np.mod(s, self.length)
        t = np.interp(phase, self.lookup_s, self.lookup_t)
        points, heading, curvature, _ = self.path.evaluate(t)
        velocity = np.interp(phase, np.r_[self.s, self.length],
                             np.r_[self.velocity, self.velocity[0]])
        return points, heading, curvature, velocity

    def project(self, xy, yaw, previous=None):
        _, indices = self.tree.query(xy, k=min(24, len(self.xy)))
        best = None
        for i in np.ravel(indices):
            error = math.atan2(math.sin(yaw-self.heading[i]), math.cos(yaw-self.heading[i]))
            if abs(error) > math.pi/2:
                continue
            phase = self.s[i]
            if previous is not None:
                delta = (phase-previous+self.length/2) % self.length-self.length/2
                if not -.35 <= delta <= 1.0:
                    continue
                phase = previous+delta
            score = np.linalg.norm(self.xy[i]-xy)**2 + .02*error**2
            if best is None or score < best[0]:
                best = (score, float(phase), float(np.linalg.norm(self.xy[i]-xy)), error)
        if best is None:
            raise ValueError('no heading-consistent local path projection')
        return best[1:]

    def horizon(self, progress, count, dt, yaw):
        rows = []
        s = progress
        for _ in range(count+1):
            p, heading, curvature, velocity = self.at(s)
            rows.append([*p, float(heading), float(velocity), float(curvature)])
            s += max(.15, float(velocity))*dt
        result = np.asarray(rows)
        result[:, 2] = np.unwrap(result[:, 2])
        result[:, 2] += 2*math.pi*round((yaw-result[0, 2])/(2*math.pi))
        return result
