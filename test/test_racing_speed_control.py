"""Offline delayed-response checks; these never start the Unity simulator."""
from collections import deque
import math
import numpy as np
import pytest
from autodrive_roboracer.mapping_controller import SpeedConfig
from autodrive_roboracer.racing_speed_control import RacingSpeedController


def reference(t, braking=4.5):
    if t < 3.:
        return max(0., 3.*t), 3.
    if t < 4.:
        return 9., 0.
    end = 4.+(9.-2.8)/braking
    if t < end:
        return 9.-braking*(t-4.), -braking
    if t < 6.5:
        return 2.8, 0.
    if t < 6.5+(9.-2.8)/3.:
        return 2.8+3.*(t-6.5), 3.
    return 9., 0.


@pytest.mark.parametrize('gain,slope,up,down', [(274.,.0388,3.5,7.2),
    (220.,.040,3.3,8.), (320.,.0375,3.8,6.5)])
@pytest.mark.parametrize('braking',[4.5,6.])
def test_delayed_braking_settles_at_apex_speed_and_returns_to_straight_speed(gain,slope,up,down,braking):
    config = SpeedConfig(target_speed=9.,speed_ceiling=12.,max_throttle=.6,
        throttle_rise_rate=.2,acceleration=3.5,coast_deceleration=braking,lateral_acceleration=6.)
    controller = RacingSpeedController(config)
    dt, speed = .02, 0.
    commands = deque([0.]*4)
    speed_measurements = deque([0.]*2)
    rows = []
    for t in np.arange(0., 11., dt):
        target,_ = reference(t,braking)
        _, feedforward = reference(t+.08,braking)
        config.target_speed = target
        speed_measurements.append(speed)
        measured = max(0., speed_measurements.popleft()+.1*math.sin(7*t)+.04*math.sin(31*t))
        throttle,_ = controller.step(measured,0.,100.,dt,trajectory_acceleration=feedforward)
        commands.append(throttle)
        applied = commands.popleft()
        force = gain*(applied-.006-slope*speed)
        bound = up if force >= 0 else down
        acceleration = bound*math.tanh(force/bound)
        speed = max(0., speed+dt*acceleration)
        rows.append([t,speed,target,throttle])
    rows = np.asarray(rows)
    apex = rows[(rows[:,0]>5.4)&(rows[:,0]<6.5)]
    assert min(apex[:,1]) > 2.3
    assert abs(np.mean(apex[-20:,1])-2.8) < .4
    assert rows[-1,1] > 8.7
    assert np.all((rows[:,3]>=0.)&(rows[:,3]<=.6))


def test_planned_deceleration_uses_partial_throttle_instead_of_full_coast():
    config=SpeedConfig(target_speed=5.,speed_ceiling=12.,max_throttle=.6,throttle_rise_rate=.2,
                       acceleration=3.5,coast_deceleration=4.5)
    controller=RacingSpeedController(config)
    controller.previous_throttle=.3
    throttle,_=controller.step(5.,0.,100.,.05,trajectory_acceleration=-4.5)
    assert .1 < throttle < .2


def test_peak_corner_demand_holds_speed_instead_of_accelerating_into_tire_saturation():
    config=SpeedConfig(target_speed=3.,speed_ceiling=12.,max_throttle=.6,
                       throttle_rise_rate=.2,lateral_acceleration=6.,acceleration=3.5)
    loop=RacingSpeedController(config)
    loop.previous_throttle=.15
    throttle,_=loop.step(3.,.4,100.,.05,trajectory_acceleration=3.5,lateral_acceleration=6.)
    assert loop.requested_acceleration == 0.
    assert throttle == pytest.approx(.006+.0388*3.)
    loop.step(3.,0.,100.,.05,trajectory_acceleration=3.5,lateral_acceleration=0.)
    assert loop.requested_acceleration > 3.


def test_restore_maintenance_throttle_releases_braking_without_extra_drive_request():
    c=SpeedConfig(target_speed=2.5,speed_ceiling=12.,max_throttle=.6,
                  throttle_rise_rate=.1,coast_deceleration=4.5,lateral_acceleration=6.4)
    loop=RacingSpeedController(c,maintenance_recovery=True,limit_corrective_braking=True,
                              neutral_preview=.18)
    loop.previous_throttle=0.
    throttle,_=loop.step(2.5,0.,100.,.05,lateral_acceleration=6.4)
    assert throttle == pytest.approx(.006+.0388*2.5)
    assert loop.requested_acceleration == 0.
    loop.step(5.,0.,100.,.05,trajectory_acceleration=-4.5)
    assert loop.requested_acceleration >= -4.5


@pytest.mark.parametrize('measurement_delay',[.04,.12,.20])
def test_corner_hold_with_slow_throttle_rise_and_delayed_speed(measurement_delay):
    c=SpeedConfig(target_speed=9.,speed_ceiling=12.,max_throttle=.6,
        throttle_rise_rate=.1,acceleration=3.5,coast_deceleration=4.5,lateral_acceleration=6.4)
    loop=RacingSpeedController(c,maintenance_recovery=True,limit_corrective_braking=True,
                              neutral_preview=.18)
    speed=0.; dt=.02;commands=deque([0.]*4)
    measurements=deque([0.]*round(measurement_delay/dt));values=[]
    for t in np.arange(0.,11.,dt):
        c.target_speed,_=reference(t)
        _,acceleration=reference(t+.08)
        measurements.append(speed)
        measured=max(0.,measurements.popleft()+.08*math.sin(13*t))
        u,_=loop.step(measured,0.,100.,dt,trajectory_acceleration=acceleration)
        commands.append(u);applied=commands.popleft()
        force=274.*(applied-.006-.0388*speed)
        bound=3.5 if force>=0 else 7.2
        speed=max(0.,speed+dt*bound*math.tanh(force/bound))
        values.append([t,speed])
    values=np.asarray(values);apex=values[(values[:,0]>5.4)&(values[:,0]<6.5),1]
    assert min(apex)>2.0
    assert abs(np.mean(apex[-20:])-2.8)<.5
    assert speed>8.5
