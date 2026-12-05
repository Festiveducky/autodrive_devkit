"""Stable wall following and an unbiased version of the original gap controller."""

import math

import numpy as np

from autodrive_roboracer.gap_controller import compute_command
from autodrive_roboracer.lidar_observations import bounded_ranges
from autodrive_roboracer.mapping_gap import MappingCommand, arc_clearance


MAPPING_MODES = ('wall_follow', 'follow_gap', 'slam_explorer')


def safe_steering(scan, config, desired, target_angle=0., front=0.):
    """Keep the requested steering when feasible; use nearby safe arcs otherwise."""
    candidates = []
    for value in sorted(set([float(np.clip(desired, -1, 1)), *np.linspace(-1., 1., 13)])):
        distance = arc_clearance(scan, value, config,
                                 lidar_to_rear=.2733+.5*config.wheelbase)
        if distance > .55:
            candidates.append((abs(value-desired), -distance, value, distance))
    if not candidates:
        return MappingCommand(reason='no collision-free mapping arc', front_clearance=front)
    _, _, steering, distance = min(candidates)
    return MappingCommand(steering=steering, target_angle=target_angle,
        target_distance=distance, path_clearance=distance, front_clearance=front,
        turn_strength=abs(steering), reason='driving')


def follow_gap_command(scan, config, previous_angle=0.):
    """Original forward gap selection with its cosine straight-ahead bonus removed."""
    command = compute_command(scan, config, previous_angle, prefer_straight=False)
    if command.reason != 'driving':
        return MappingCommand(**vars(command))
    return safe_steering(scan, config, command.steering, command.target_angle,
                         command.front_clearance)


class WallFollower:
    """Follow one fixed wall, using its direction and perpendicular distance.

    The side never changes as competing openings appear. A local line fit uses
    many observed returns instead of chasing individual deepest rays or frontiers.
    """

    def __init__(self, side=-1, distance=.65):
        if side not in (-1, 1) or not math.isfinite(distance) or distance <= 0:
            raise ValueError('invalid wall-following side or distance')
        self.side, self.distance = side, distance

    def command(self, scan, config):
        normal = compute_command(scan, config)
        if normal.reason in ('invalid scan geometry', 'scan must cover right, front, and left'):
            return MappingCommand(reason=normal.reason)
        observed = bounded_ranges(scan.ranges, scan.range_min, scan.range_max)
        angles = scan.angle_min+np.arange(len(scan.ranges))*scan.angle_increment
        selected = (observed.valid & ~observed.beyond_range
                    & (angles*self.side > math.radians(35))
                    & (angles*self.side < math.radians(115)))
        points = observed.distance_m[:, None]*np.column_stack((np.cos(angles), np.sin(angles)))
        selected &= (points[:, 0] > -.35) & (points[:, 0] < 2.)
        selected &= np.abs(points[:, 1]) < 3.
        wall = points[selected]
        desired = 0.
        angle = 0.
        if len(wall) >= 8 and np.ptp(wall[:, 0]) > .25:
            slope, intercept = np.polyfit(wall[:, 0], wall[:, 1], 1)
            residual = np.abs(wall[:, 1]-slope*wall[:, 0]-intercept)
            inliers = residual <= max(.04, 2.*float(np.median(residual)))
            if np.count_nonzero(inliers) >= 8:
                slope, intercept = np.polyfit(wall[inliers, 0], wall[inliers, 1], 1)
            angle = math.atan(float(slope))
            distance = abs(float(intercept))/math.sqrt(1+slope*slope)
            curvature = 2.*angle+self.side*1.8*(distance-self.distance)
            desired = math.atan(config.wheelbase*curvature)/config.max_steering_angle
        # A closing front wall requires turning away from the followed wall.
        # Don't counteract a clearly observed bend toward that same side.
        front = normal.front_clearance
        if front < 1.6 and angle*self.side < .15:
            desired -= self.side*.9*max(0., 1-front/1.6)
        return safe_steering(scan, config, float(np.clip(desired, -1, 1)), angle, front)
