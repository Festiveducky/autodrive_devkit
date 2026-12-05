"""Gap following with a small bicycle-arc check for tight exploration turns."""

import math
from dataclasses import dataclass

import numpy as np

from autodrive_roboracer.gap_controller import (
    DriveCommand, choose_target, compute_command, inflate_obstacles, sanitize_ranges,
)


@dataclass
class MappingCommand(DriveCommand):
    """Arc clearance is measured along the driven curve, not a ray into a corner wall."""

    path_clearance: float = 0.


def arc_clearance(scan, steering, config, horizon=2., *, lidar_to_rear=.2733):
    """Swept rectangle against scan hits, with a visibility check ahead of the car.

    Uses the existing vehicle footprint and LiDAR mounting offset. Unknown rays
    block the preview; +infinity represents visible open space. Rear blind space
    is not claimed free: the preview front must remain in the observed field.
    """
    ranges = np.asarray(sanitize_ranges(scan.ranges, scan.range_min, scan.range_max))
    angles = scan.angle_min+np.arange(len(ranges))*scan.angle_increment
    valid = (ranges >= scan.range_min) & (ranges < scan.range_max)
    obstacles = ranges[valid, None]*np.column_stack(
        (np.cos(angles[valid]), np.sin(angles[valid])))
    travel = np.arange(0., horizon+.025, .05)
    curvature = math.tan(steering*config.max_steering_angle)/config.wheelbase
    yaw = curvature*travel
    if abs(curvature) < 1e-8:
        x, y = travel-lidar_to_rear, np.zeros_like(travel)
    else:
        x, y = np.sin(yaw)/curvature-lidar_to_rear, (1-np.cos(yaw))/curvature
    cosine, sine = np.cos(yaw), np.sin(yaw)
    margin = max(.03, config.clearance-.14)
    blocked = np.zeros(len(travel), dtype=bool)
    if len(obstacles):
        dx, dy = obstacles[:, 0]-x[:, None], obstacles[:, 1]-y[:, None]
        local_x = dx*cosine[:, None]+dy*sine[:, None]
        local_y = -dx*sine[:, None]+dy*cosine[:, None]
        blocked |= np.any((local_x > -.12-margin) & (local_x < .40+margin)
                          & (np.abs(local_y) < .14+margin), axis=1)
    # Probe the leading footprint rather than assuming arbitrary unseen space.
    for lateral in (-.14, 0., .14):
        px = x+(.40+margin)*cosine-lateral*sine
        py = y+(.40+margin)*sine+lateral*cosine
        bearing = np.arctan2(py, px)
        index = np.rint((bearing-scan.angle_min)/scan.angle_increment).astype(int)
        inside = (index >= 0) & (index < len(ranges))
        measured = ranges[np.clip(index, 0, len(ranges)-1)]
        blocked |= ~inside | (np.hypot(px, py) > measured+.02)
    bad = np.flatnonzero(blocked)
    return max(0., float(travel[bad[0]]-.05)) if len(bad) else float(travel[-1])


def compute_mapping_command(scan, config, previous_angle=0.):
    """Keep ordinary gap following; preview a few bounded arcs for sharp openings."""
    normal = compute_command(scan, config, previous_angle)
    if normal.reason in ('invalid scan geometry', 'scan must cover right, front, and left'):
        return MappingCommand(reason=normal.reason)
    ranges = sanitize_ranges(scan.ranges, scan.range_min, scan.range_max)
    angles = [scan.angle_min+i*scan.angle_increment for i in range(len(ranges))]
    inflated = inflate_obstacles(ranges, scan.angle_increment, config.clearance)
    target = choose_target(angles, inflated, previous_angle)
    gap_angle = angles[target]
    radius = config.wheelbase/math.tan(config.max_steering_angle)
    sharp = abs(gap_angle) > math.radians(config.sharp_turn_angle)
    near_turn = normal.front_clearance < 2*radius+.40+config.clearance
    if normal.reason == 'driving' and not sharp and not near_turn:
        return MappingCommand(**vars(normal), path_clearance=min(
            normal.front_clearance, normal.target_distance))
    candidates = []
    for steering in np.linspace(-1., 1., 13):
        distance = arc_clearance(scan, float(steering), config)
        # A curved path needs at least room for a meaningful low-speed advance.
        if distance <= .55:
            continue
        curvature = math.tan(steering*config.max_steering_angle)/config.wheelbase
        endpoint_angle = .5*curvature*min(distance, 2.)
        alignment = math.cos(endpoint_angle-gap_angle)
        continuity = math.cos(endpoint_angle-previous_angle)
        score = distance+alignment+.05*continuity
        candidates.append((score, float(steering), distance, endpoint_angle))
    if not candidates:
        return MappingCommand(front_clearance=normal.front_clearance,
                              reason='no collision-free mapping arc')
    _, steering, distance, angle = max(candidates)
    return MappingCommand(steering=steering, target_angle=angle,
                          target_distance=distance, front_clearance=normal.front_clearance,
                          reason='driving', turn_strength=min(1., abs(steering)),
                          path_clearance=distance)
