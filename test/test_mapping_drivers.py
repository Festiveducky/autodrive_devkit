"""Stable fixed-wall tracking and the independently selectable unbiased gap mode."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from autodrive_roboracer.gap_controller import ControllerConfig, choose_target
from autodrive_roboracer.mapping_drivers import WallFollower, follow_gap_command
from test_mapping_exploration import hairpin_grid, scan_at


def corridor_scan(offset=0., yaw=0., noise=0.):
    angles = np.linspace(-3*math.pi/4, 3*math.pi/4, 361)
    dy = np.sin(angles+yaw)
    with np.errstate(divide='ignore', invalid='ignore'):
        ranges = np.where(dy > 0, (.65-offset)/dy, (-.65-offset)/dy)
    ranges[np.abs(dy) < 1e-8] = 10.
    ranges = np.minimum(ranges, 10.)
    ranges += noise*np.sin(np.arange(len(angles))*1.7)
    return SimpleNamespace(ranges=ranges.tolist(), angle_min=float(angles[0]),
        angle_increment=float(angles[1]-angles[0]), range_min=.06, range_max=10.)


def test_unbiased_gap_removes_forward_bonus_and_preserves_old_default():
    angles, distances = [-math.pi/3, 0., math.pi/3], [3., 4., 4.3]
    assert choose_target(angles, distances, 0.) == 1
    assert choose_target(angles, distances, 0., prefer_straight=False) == 2


def test_fixed_wall_has_no_left_right_chatter_with_alternating_scan_noise():
    config = ControllerConfig(clearance=.25)
    follower = WallFollower()
    commands = [follower.command(corridor_scan(noise=sign*.015), config)
                for sign in [1, -1]*20]
    assert all(c.reason == 'driving' for c in commands)
    steering = [c.steering for c in commands]
    assert max(abs(v) for v in steering) < .03
    assert max(abs(a-b) for a, b in zip(steering, steering[1:])) < .03
    assert follower.side == -1


@pytest.mark.parametrize('side', [-1, 1])
def test_wall_distance_and_heading_corrections_have_correct_sign(side):
    config = ControllerConfig(clearance=.25)
    follower = WallFollower(side=side)
    # Move toward either wall; both controllers should steer away from that wall.
    command = follower.command(corridor_scan(offset=.15*side), config)
    assert command.reason == 'driving'
    assert command.steering*side < 0
    command = follower.command(corridor_scan(yaw=.15), config)
    assert command.steering < 0


def test_gap_and_wall_stop_for_unknown_scan_and_start_in_recorded_open_area():
    from pathlib import Path
    from autodrive_roboracer.mapping_controller import conservative_scan
    config = ControllerConfig(clearance=.25)
    with np.load(Path(__file__).parent/'fixtures/mapping_open_start.npz') as data:
        scan = SimpleNamespace(**{k: float(data[k]) for k in
            ('angle_min', 'angle_increment', 'range_min', 'range_max')}, ranges=data['ranges'].tolist())
    scan = conservative_scan(scan)
    assert WallFollower().command(scan, config).reason == 'driving'
    assert follow_gap_command(scan, config).reason == 'driving'
    scan.ranges = [math.nan]*len(scan.ranges)
    assert WallFollower().command(scan, config).reason != 'driving'
    assert follow_gap_command(scan, config).reason != 'driving'


def test_wall_follower_traverses_hairpin_without_turning_back_or_circling():
    grid = hairpin_grid()
    config = ControllerConfig(clearance=.25)
    follower = WallFollower()
    pose = np.array([5., 5.65, 0.])
    for step in range(400):
        command = follower.command(scan_at(grid, pose), config)
        assert command.reason == 'driving', (step, pose, command.reason)
        travel = .04
        dyaw = travel*math.tan(command.steering*config.max_steering_angle)/config.wheelbase
        heading = pose[2]
        pose[:2] += travel*np.array([math.cos(heading+dyaw/2), math.sin(heading+dyaw/2)])
        pose[:2] += .5*config.wheelbase*np.array([math.cos(heading+dyaw)-math.cos(heading),
                                               math.sin(heading+dyaw)-math.sin(heading)])
        pose[2] += dyaw
        assert abs(pose[2]) < 1.5*math.pi
        if pose[0] < 3. and pose[1] < 3. and math.cos(pose[2]) < -.8:
            break
    else:
        raise AssertionError(('did not traverse hairpin', pose))
