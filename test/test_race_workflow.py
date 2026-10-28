"""Mapping closure and automatic pace gates across different loop geometries."""

import math
import numpy as np
import pytest

from autodrive_roboracer.race_workflow import (
    LoopClosure, PaceProgress, PathAcquisition, coasting_handoff,
)
from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap


def test_coasting_gate_checks_future_body_not_just_current_pose():
    free = np.ones((100, 200), dtype=bool)
    free[:, 120:] = False
    grid = TrackMap(free, .05)
    vehicle = PlanningConfig()
    stopped = coasting_handoff(grid, [4., 2., 0.], 0., 0., vehicle)
    moving = coasting_handoff(grid, [4., 2., 0.], 1., 0., vehicle)
    assert stopped['valid']
    assert not moving['valid']
    assert moving['stopping_distance_m'] == pytest.approx(2.35)


def test_coasting_gate_rejects_angled_body_near_wall_and_unknown_cells():
    free = np.ones((100, 200), dtype=bool)
    free[:20] = False
    grid = TrackMap(free, .05, occupied=np.zeros_like(free))
    vehicle = PlanningConfig()
    assert coasting_handoff(grid, [3., 1.7, 0.], 0., 0., vehicle)['valid']
    assert not coasting_handoff(grid, [3., 1.25, -.4], .5, .5, vehicle)['valid']
    assert not coasting_handoff(None, [0., 0., 0.], 0., 0., vehicle)['valid']
    assert not coasting_handoff(grid, [3., 2., 0.], math.nan, 0., vehicle)['valid']


@pytest.mark.parametrize('direction', [-1, 1])
def test_coasting_gate_curved_sweep_is_rigid_transform_invariant(direction):
    free = np.ones((160, 200), dtype=bool)
    free[:10] = False
    free[:, :10] = False
    config = PlanningConfig()
    grid = TrackMap(free, .05)
    pose = np.array([3., 3., .2])
    original = coasting_handoff(grid, pose, 1., direction*.3, config)
    angle = .7
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    shifted = np.r_[pose[:2]@rotation.T+[4., -2.], pose[2]+angle]
    moved = coasting_handoff(TrackMap(free, .05, (4., -2., angle)),
                             shifted, 1., direction*.3, config)
    assert original['valid'] == moved['valid']
    assert original['minimum_clearance_m'] == pytest.approx(moved['minimum_clearance_m'])


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('axes', [(2., 2.), (5., 1.5)])
def test_loop_direction_translation_and_return(direction, axes):
    gate = LoopClosure()
    closed = False
    for i in range(241):
        t = direction*2*math.pi*i/240
        x, y = 14+axes[0]*math.cos(t), -8+axes[1]*math.sin(t)
        yaw = math.atan2(direction*axes[1]*math.cos(t), -direction*axes[0]*math.sin(t))
        closed |= gate.observe([x, y, yaw])
    assert closed
    assert gate.clockwise == (direction < 0)


def test_stationary_pose_noise_and_jumps_cannot_close_a_lap():
    gate = LoopClosure()
    for _ in range(100):
        assert not gate.observe([0., 0., 0.])
    assert gate.distance == 0
    assert not gate.observe([math.nan, 0., 0.])
    assert not gate.observe([2., 0., 0.])
    assert gate.distance == 0
    assert gate.map_corrections == 1
    assert not gate.observe([2., 0., 0.])


def test_initial_angled_pose_can_return_to_settled_route_heading():
    gate = LoopClosure()
    gate.observe([0., 0., .9])
    for x in np.linspace(.1, 2., 20):
        gate.observe([float(x), 0., 0.])
    for x in np.linspace(2.1, 5., 30):
        gate.observe([float(x), 0., 0.])
    for y in np.linspace(.1, 2., 20):
        gate.observe([5., float(y), math.pi/2])
    for x in np.linspace(4.9, -1., 60):
        gate.observe([float(x), 2., math.pi])
    for y in np.linspace(1.9, 0., 20):
        gate.observe([-1., float(y), -math.pi/2])
    closed = False
    for x in np.linspace(-.9, 1., 20):
        closed |= gate.observe([float(x), 0., 0.])
    assert closed


def status(progress, healthy=True):
    return dict(progress_m=progress, route_length_m=10., healthy=healthy,
                localization_recovery=False, tracking_error_m=.03,
                pose_uncertainty_radius_m=0.)


def test_pace_requires_complete_clean_laps_and_honors_limit():
    gate = PaceProgress(2., 2.5)
    assert gate.observe(status(100)) is None
    assert gate.observe(status(110)) is None
    assert gate.observe(status(120)) == 2.5
    gate.accepted(2.5)
    assert gate.observe(status(130)) is None
    assert gate.observe(status(140)) is None
    assert gate.laps == 4


def test_one_rejection_prevents_pace_increase_but_does_not_stop_driver():
    gate = PaceProgress()
    gate.observe(status(0))
    gate.observe(status(5, healthy=False))
    assert gate.observe(status(10)) is None
    assert gate.observe(status(20)) is None
    assert gate.observe(status(30)) == 2.5


def test_missing_lap_cannot_earn_increase_or_invalid_pace():
    gate = PaceProgress()
    gate.observe(status(0))
    assert gate.observe(status(30)) is None
    with pytest.raises(ValueError):
        gate.accepted(3.)
    with pytest.raises(ValueError):
        PaceProgress(3., 2.)


def test_healthy_heartbeat_cannot_spoil_a_lap_or_consume_a_physical_stamp():
    gate = PaceProgress()
    gate.observe(dict(status(0), stamp_s=1.))
    gate.observe(dict(status(5, healthy=False), stamp_s=2., heartbeat=True,
                      input_ready=True, reason='waiting for fresh physical control step'))
    assert gate.observe(dict(status(10), stamp_s=2.)) is None
    assert gate.observe(dict(status(20), stamp_s=3.)) == 2.5
    assert gate.laps == 2


def test_profile_saturation_requires_two_clean_laps_at_the_final_pace():
    gate = PaceProgress(2., 12.)
    gate.limit_to_profile(2.7)
    for distance in (0, 10):
        assert gate.observe(status(distance)) is None
    assert gate.observe(status(20)) == 2.5
    gate.accepted(2.5)
    assert not gate.maximum_validated
    gate.observe(status(30))
    assert gate.observe(status(40)) == 2.7
    gate.accepted(2.7)
    assert not gate.maximum_validated
    gate.observe(status(50))
    gate.observe(status(60))
    assert gate.maximum_validated
    with pytest.raises(ValueError):
        gate.limit_to_profile(float('nan'))


def acquisition_status(stamp, error=.03, heading=.02, **changes):
    result = dict(stamp_s=stamp, enabled=True, input_ready=True, healthy=True,
                  localization_recovery=False, tracking_error_m=error,
                  heading_error_rad=heading, reason='tracking', fault=None)
    result.update(changes)
    return result


def test_path_capture_requires_sustained_position_and_heading_alignment():
    capture = PathAcquisition()
    assert not capture.observe(acquisition_status(0., error=.5))
    assert not capture.observe(acquisition_status(.1, heading=.3))
    for t in np.arange(.2, 1., .1):
        assert not capture.observe(acquisition_status(float(t)))
    assert capture.observe(acquisition_status(1.))


def test_duplicate_or_heartbeat_status_cannot_finish_capture():
    capture = PathAcquisition()
    assert not capture.observe(acquisition_status(1.))
    for _ in range(50):
        assert not capture.observe(acquisition_status(1.))
    assert not capture.observe(acquisition_status(5., heartbeat=True))
    assert not capture.observe(acquisition_status(
        6., reason='waiting for fresh physical control step'))
    assert not capture.observe(acquisition_status(7.))  # A real gap restarts the interval.
    assert capture.since == 7.


def test_capture_loses_its_interval_on_bad_pose_or_localization_recovery():
    capture = PathAcquisition()
    for t in (0., .2, .4, .6):
        assert not capture.observe(acquisition_status(t))
    assert not capture.observe(acquisition_status(.7, localization_recovery=True))
    assert capture.since is None
    assert not capture.observe(acquisition_status(.8))
    assert not capture.observe(acquisition_status(1., input_ready=False))
    assert capture.since is None


def test_full_speed_start_does_not_delay_an_already_aligned_car():
    from autodrive_roboracer.race_workflow import InitialPathCapture
    capture = InitialPathCapture(.02, .03)
    assert not capture.active
    assert math.isinf(capture.limit(1., .02, .03))


def test_off_line_start_only_releases_full_profile_after_sustained_alignment():
    from autodrive_roboracer.race_workflow import InitialPathCapture
    capture = InitialPathCapture(.4, .2)
    assert capture.limit(0., .4, .2) == .5
    for t in np.arange(.1, .9, .1):
        assert capture.limit(float(t), .02, .02) == .5
    assert math.isinf(capture.limit(.9, .02, .02))
    assert not capture.active
