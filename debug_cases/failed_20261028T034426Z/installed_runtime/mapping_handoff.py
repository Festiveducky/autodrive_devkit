"""Bounded low-speed positioning before stopping the exploration driver."""
import math
import numpy as np

from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world


def rear_axle_pose(center, vehicle):
    pose = np.array(center, dtype=float, copy=True)
    pose[:2] -= .5*vehicle.wheelbase*np.array([math.cos(pose[2]), math.sin(pose[2])])
    return pose


def parking_steering(grid, center, vehicle, horizon=.8):
    """Choose a short forward arc improving full-body map clearance.

    This only proposes steering. The driver independently checks the current
    LiDAR sweep before applying it, and caps positioning speed at 0.35 m/s.
    A marginal starting pose can recover without moving deeper into the wall.
    """
    if grid is None or np.shape(center) != (3,) or not np.isfinite(center).all():
        return None
    rear = rear_axle_pose(center, vehicle)
    offsets = footprint_offsets(vehicle, dense=True)
    initial = float(grid.clearance(footprint_world(rear[None, :2], rear[2:3], offsets)).min())
    s = np.linspace(0., horizon, int(math.ceil(horizon/.025))+1)
    co, si = math.cos(rear[2]), math.sin(rear[2])
    rotation = np.array([[co, si], [-si, co]])
    best = None
    for steering in np.linspace(-1., 1., 17):
        k = math.tan(steering*vehicle.max_steering_angle)/vehicle.wheelbase
        yaw = k*s
        local = (np.c_[s, np.zeros_like(s)] if abs(k) < 1e-8 else
                 np.c_[np.sin(yaw)/k, (1-np.cos(yaw))/k])
        body = footprint_world(local@rotation+rear[:2], rear[2]+yaw, offsets)
        clearance = grid.clearance(body).min(axis=1)
        # Never enter blocked/unknown footprint cells or worsen the marginal
        # starting clearance. Once clear, retain at least the physical margin.
        floor = min(initial, vehicle.safety_margin)
        if clearance.min() <= 0. or clearance.min() < floor-.002:
            continue
        end = float(clearance[-max(2, len(s)//4):].min())
        score = end+.15*float(clearance.mean())-.015*abs(steering)
        if best is None or score > best['score']:
            best = dict(steering=float(steering), score=score, initial_clearance_m=initial,
                        endpoint_clearance_m=end, minimum_clearance_m=float(clearance.min()))
    return best


class HandoffBudget:
    """Bound positioning by integrated measured travel and wall time."""
    def __init__(self, now, maximum_distance=3., maximum_seconds=15.):
        self.started = self.last = now
        self.distance = 0.
        self.maximum_distance, self.maximum_seconds = maximum_distance, maximum_seconds

    def observe(self, now, speed):
        if not math.isfinite(speed) or not math.isfinite(now) or now < self.last:
            raise RuntimeError('invalid handoff motion telemetry')
        self.distance += abs(speed)*(now-self.last)
        self.last = now
        if self.distance > self.maximum_distance or now-self.started > self.maximum_seconds:
            raise RuntimeError('no clear stopping position within the 3 m / 15 s handoff limit')
