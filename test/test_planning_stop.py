"""Stationary planning is independent of clearance required for driving."""
import math

import pytest

from autodrive_roboracer.race_workflow import planning_stop_status


def test_stopped_car_can_plan_with_a_failed_clearance_diagnostic():
    control = dict(throttle=0., healthy=True, speed_m_s=-6.7e-7)
    assert planning_stop_status(-6.4e-7, control, True, True)['valid']


@pytest.mark.parametrize('speed,control,velocity_fresh,control_fresh', [
    (.1, dict(throttle=0.), True, True),
    (-.2, dict(throttle=0.), True, True),
    (math.nan, dict(throttle=0.), True, True),
    (0., dict(throttle=.02), True, True),
    (0., dict(throttle=math.nan), True, True),
    (0., dict(throttle=0.), False, True),
    (0., dict(throttle=0.), True, False),
    (0., None, True, True),
    (0., {}, True, True),
])
def test_motion_missing_data_or_nonzero_throttle_blocks_planning(
        speed, control, velocity_fresh, control_fresh):
    assert not planning_stop_status(speed, control, velocity_fresh, control_fresh)['valid']
