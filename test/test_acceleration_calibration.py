"""Synthetic calibration trials only; no bridge or simulator is started."""
from dataclasses import replace
import math

import pytest

from autodrive_roboracer.acceleration_calibration import (
    AccelerationCalibration, CalibrationConfig, straight_clearance,
)
from autodrive_roboracer.racing_manager import command


def step(p, t, speed=0., forward=10., side=.6, yaw=0., steering=0.,
         collision=0, epoch=0, healthy=True):
    return p.step(t, speed, forward, side, yaw, steering, collision, epoch, healthy)


def armed():
    p = AccelerationCalibration()
    for i in range(42):
        step(p, i*.05)
    assert p.phase == 'accelerating'
    return p


def test_one_bounded_pulse_then_coast_and_completion_never_reaccelerates():
    p = armed()
    previous = p.throttle
    t = 2.05
    for i in range(1, 31):
        t += .05
        throttle = step(p, t, speed=i*.1)
        assert 0 <= throttle <= .25
        assert throttle-previous <= .2*.05+1e-9
        previous = throttle
    assert p.phase == 'coasting' and throttle == 0.
    for speed in [2., 1., .5]+[0.]*25:
        t += .05
        assert step(p, t, speed=speed) == 0.
    assert p.phase == 'completed'
    assert step(p, t+.05, speed=0.) == 0.


@pytest.mark.parametrize('changes', [dict(forward=7.9), dict(side=.2), dict(speed=.2),
                                    dict(yaw=.21), dict(steering=.05), dict(healthy=False)])
def test_start_refuses_short_straights_moving_car_turns_and_missing_sensors(changes):
    p = AccelerationCalibration()
    for i in range(80):
        assert step(p, i*.05, **changes) == 0.
    assert p.phase == 'waiting'


@pytest.mark.parametrize('changes', [dict(healthy=False), dict(collision=1), dict(epoch=1),
                                    dict(yaw=.3), dict(steering=.1), dict(side=.2),
                                    dict(forward=.1), dict(speed=float('nan'))])
def test_fault_latches_zero_even_if_sensors_recover(changes):
    p = armed()
    assert step(p, 2.1, **changes) == 0.
    assert p.phase == 'aborted'
    assert step(p, 2.15) == 0.


def test_duplicate_physics_ticks_do_not_advance_throttle_or_phase():
    p = armed()
    prior, since = p.throttle, p.phase_since
    for _ in range(30):
        assert step(p, 2.05) == prior
    assert p.phase_since == since
    step(p, 2.04)
    assert p.phase == 'aborted' and p.throttle == 0.


def test_initial_sensor_interruption_restarts_the_stationary_baseline():
    p = AccelerationCalibration()
    step(p, 0.)
    step(p, .1, healthy=False)
    assert step(p, 10.) == 0. and p.phase == 'waiting'
    for i in range(1, 40):
        assert step(p, 10.+i*.05) == 0.
    step(p, 12.)
    assert p.phase == 'accelerating'


def test_large_physics_gap_does_not_create_an_acceleration_jump():
    p = armed()
    assert step(p, 3.) == 0.
    assert p.phase == 'aborted'


def test_running_out_of_room_releases_throttle_before_target():
    p = armed()
    assert step(p, 2.1, speed=2., forward=2.) == 0.
    assert p.phase == 'coasting' and p.peak_speed < p.config.target_speed


def test_pulse_and_coast_timeouts_are_bounded():
    p = armed()
    for i in range(1, 84):
        step(p, 2.05+i*.05, speed=.2)
    assert p.phase == 'coasting'
    for i in range(84, 250):
        step(p, 2.05+i*.05, speed=.2)
    assert p.phase == 'aborted' and p.throttle == 0.


def scan(distance_fn):
    amin, inc = -math.pi*.75, math.pi/720
    angles = [amin+i*inc for i in range(1081)]
    return [distance_fn(a) for a in angles], amin, inc, .06, 10.


def test_lidar_straight_corridor_distinguishes_side_walls_from_end_wall():
    def corridor(a):
        side = .7/max(abs(math.sin(a)), 1e-12)
        end = 9./max(math.cos(a), 1e-12) if abs(a) < math.pi/2 else math.inf
        return min(side, end, 10.)
    forward, side = straight_clearance(*scan(corridor))
    assert forward == pytest.approx(8.5, abs=.02)
    assert side == pytest.approx(.7)


def test_lidar_obstacle_and_unknown_beams_block_the_tube():
    ranges, amin, inc, near, far = scan(lambda _: math.inf)
    center = round(-amin/inc)
    ranges[center] = 2.
    assert straight_clearance(ranges, amin, inc, near, far)[0] == 1.5
    for invalid in (0., float('nan'), -math.inf):
        ranges[center] = invalid
        assert straight_clearance(ranges, amin, inc, near, far) == (0., 0.)
    assert straight_clearance([1.]*10, 0., inc, near, far) == (0., 0.)


def test_calibration_dispatch_needs_no_saved_route_and_retains_output_path():
    result = command('calibrate', 'track_3', 3, '', '/tmp/calibration')
    assert result[:3] == ['python3', '-m', 'autodrive_roboracer.calibration_session']
    assert 'output_dir:=/tmp/calibration' in result and 'use_sim_time:=true' in result
    higher = command('calibrate', 'track_3', 3, '', '/tmp/calibration4', calibration_speed=4.)
    assert 'target_speed:=4.0' in higher


def test_config_does_not_allow_a_maximum_speed_or_full_throttle_experiment():
    for changes in (dict(target_speed=6.), dict(maximum_throttle=1.), dict(settle_seconds=0.)):
        with pytest.raises(ValueError):
            replace(CalibrationConfig(), **changes)
