"""Clear stopping positions, frame consistency and bounded positioning."""
import math

import numpy as np
import pytest

from autodrive_roboracer.mapping_handoff import rear_axle_pose, parking_steering, HandoffBudget
from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap
from autodrive_roboracer.race_workflow import coasting_handoff


def test_rear_axle_conversion_matches_tracker_reference():
    v = PlanningConfig()
    np.testing.assert_allclose(rear_axle_pose([2., 3., math.pi/2], v),
                               [2., 3.-.165, math.pi/2])


@pytest.mark.parametrize('side', [-1, 1])
def test_short_positioning_move_finds_a_full_clearance_stop(side):
    free = np.zeros((70, 160), dtype=bool)
    free[10:50, 2:-2] = True
    grid, vehicle = TrackMap(free, .05), PlanningConfig()
    center = np.array([2., .85 if side > 0 else 2.15, 0.])
    initial = coasting_handoff(grid, rear_axle_pose(center, vehicle), .35, 0., vehicle)
    assert not initial['valid']
    for step in range(170):
        proposal = parking_steering(grid, center, vehicle)
        assert proposal is not None
        if step == 0:
            assert proposal['steering']*side > 0
        steer = proposal['steering']
        stop = coasting_handoff(grid, rear_axle_pose(center, vehicle), .35, steer, vehicle)
        if stop['valid']:
            break
        rear = rear_axle_pose(center, vehicle)
        ds = .0175
        rear[:2] += ds*np.array([math.cos(rear[2]), math.sin(rear[2])])
        rear[2] += math.tan(steer*vehicle.max_steering_angle)/vehicle.wheelbase*ds
        center = rear.copy()
        center[:2] += .5*vehicle.wheelbase*np.array([math.cos(center[2]), math.sin(center[2])])
    assert stop['valid']
    assert step*.0175 < 3.
    assert stop['minimum_clearance_m'] >= vehicle.clearance_required


def test_blocked_or_unknown_map_cannot_propose_parking_motion():
    assert parking_steering(TrackMap(np.zeros((50, 50)), .05), [1., 1., 0.], PlanningConfig()) is None
    assert parking_steering(None, [1., 1., 0.], PlanningConfig()) is None


@pytest.mark.parametrize('time,speed', [(16., 0.), (10., .4)])
def test_positioning_cannot_continue_for_another_lap(time, speed):
    with pytest.raises(RuntimeError, match='handoff limit'):
        HandoffBudget(0.).observe(time, speed)
