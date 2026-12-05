"""Sharp-turn geometry tests independent of any recorded competition track."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from autodrive_roboracer.gap_controller import ControllerConfig
from autodrive_roboracer.mapping_gap import arc_clearance, compute_mapping_command


def hairpin_scan(turn=150., approach=1.5, width=1.4):
    angles = np.linspace(-3*math.pi/4, 3*math.pi/4, 361)
    distance = np.arange(.06, 10.01, .02)
    points = (np.array([-approach+.2733, 0.])
              + distance[:, None, None]*np.column_stack((np.cos(angles), np.sin(angles))))
    end = 10*np.array([math.cos(math.radians(turn)), math.sin(math.radians(turn))])

    def distance_to_segment(a, b):
        t = np.clip(np.sum((points-a)*(b-a), axis=2)/np.sum((b-a)**2), 0., 1.)
        return np.linalg.norm(points-(a+t[:, :, None]*(b-a)), axis=2)
    inside = np.minimum(distance_to_segment(np.array([-10., 0]), np.zeros(2)),
                        distance_to_segment(np.zeros(2), end)) < width/2
    first = np.argmax(~inside, axis=0)
    ranges = distance[first]
    ranges[np.all(inside, axis=0)] = math.inf
    return SimpleNamespace(ranges=ranges.tolist(), angle_min=float(angles[0]),
                           angle_increment=float(angles[1]-angles[0]),
                           range_min=.06, range_max=10.)


@pytest.mark.parametrize('turn', [-150., -120., 120., 150.])
def test_sharp_opening_chooses_feasible_turn_before_front_wall(turn):
    config = ControllerConfig(clearance=.25)
    scan = hairpin_scan(turn, approach=2. if abs(turn) == 150. else 1.)
    command = compute_mapping_command(scan, config)
    assert command.reason == 'driving'
    assert command.steering*turn > 0
    assert command.path_clearance > .55
    assert arc_clearance(scan, command.steering, config) >= command.path_clearance


def test_solid_wall_invalid_beams_and_too_late_turn_remain_blocked():
    config = ControllerConfig(clearance=.25)
    scan = hairpin_scan(150., approach=.05)
    scan.ranges = [.2]*len(scan.ranges)
    assert compute_mapping_command(scan, config).reason != 'driving'
    scan.ranges = [math.nan]*len(scan.ranges)
    assert compute_mapping_command(scan, config).reason != 'driving'


@pytest.mark.parametrize('previous_angle', [-1.6, 0., 1.6])
def test_open_straight_preserves_straight_gap_behavior(previous_angle):
    scan = hairpin_scan(0., approach=5.)
    command = compute_mapping_command(scan, ControllerConfig(clearance=.25), previous_angle)
    assert command.reason == 'driving'
    assert abs(command.steering) < .05
