"""Causal short-term velocity fusion, including the user's actual braking trace."""
import json
import gzip
from pathlib import Path

import numpy as np
import pytest

from autodrive_roboracer.longitudinal_velocity import LongitudinalVelocity
from autodrive_roboracer.local_odometry import WheelTracker


@pytest.mark.parametrize('filename', ['longitudinal_calibration_20261031.json',
                                    'longitudinal_calibration_4mps_20261031.json'])
def test_recorded_braking_rejects_false_wheel_zero_without_using_truth(filename):
    events = json.loads((Path(__file__).parent/'fixtures'/filename)
                       .read_text())['events']
    observer = LongitudinalVelocity()
    wheels = WheelTracker()
    estimates, truth = [], []
    for row in events:
        t = row['sensor_stamp_s']
        if row['stream'] == 'imu':
            observer.imu(t, row['linear_acceleration'][0], row['angular_velocity'][2])
            estimate = observer.estimate(t)
            if estimate is not None:
                estimates.append([t, estimate['speed']])
        elif row['stream'] in ('left_encoder', 'right_encoder'):
            pair = wheels.observe(row['stream'].split('_')[0], t, row['positions'][0])
            if pair is not None:
                t = pair[0]
                current, earlier = wheels.position(t), wheels.position(t-.1)
                if current is not None and earlier is not None:
                    observer.wheel(t, (current-earlier)*.059/.1)
        elif row['stream'] == 'lidar_speed':
            observer.scan(t, row['value'])
        else:
            truth.append([t, row['value']])
    estimates, truth = np.array(estimates), np.array(truth)
    actual = np.interp(estimates[:, 0], truth[:, 0], truth[:, 1])
    moving = actual > .5
    assert np.sqrt(np.mean((estimates[moving, 1]-actual[moving])**2)) < .15
    assert not np.any((estimates[:, 1] < .1) & moving)
    assert observer.rejected_wheels >= 5
    assert abs(estimates[-1, 1]-actual[-1]) < .3


def initialized(speed=3.):
    observer = LongitudinalVelocity()
    observer.imu(1., 0., 0.)
    observer.wheel(1., speed)
    return observer


def test_unobserved_drift_expires_instead_of_becoming_a_stationary_measurement():
    observer = initialized()
    for t in np.arange(1.05, 2., .05):
        observer.imu(float(t), 0., 0.)
        observer.wheel(float(t), 0.)
    assert observer.estimate(1.95) is None
    assert observer.speed > 2.


def test_imu_gap_invalidates_motion_and_large_innovation_cannot_reanchor_zero():
    observer = initialized()
    observer.imu(1.3, -1., 0.)
    observer.wheel(1.3, 0.)
    assert observer.estimate(1.3) is None


def test_turns_have_a_shorter_prediction_window():
    observer = initialized()
    for t in (1.05, 1.1, 1.15, 1.2):
        observer.imu(t, 0., 1.)
    assert observer.estimate(1.2) is None


def test_turn_braking_scans_override_frozen_prediction_and_recover_at_rest():
    observer = initialized(5.)
    for t in np.arange(1.05, 2.21, .05):
        t = float(t)
        observer.imu(t, -6., 1.)
        actual = max(0., 5.-6.*(t-1.))
        observer.scan(t, actual)
    estimate = observer.estimate(2.2)
    assert estimate is not None and estimate['speed'] < .1


def test_expired_prediction_requires_consistent_scans_not_one_false_zero():
    observer = initialized(4.)
    for t in np.arange(1.05, 2.01, .05):
        observer.imu(float(t), 0., 0.)
    assert observer.estimate(2.) is None
    assert not observer.scan(2., 0.)
    assert observer.speed == 4.
    observer.imu(2.05, 0., 0.)
    assert not observer.scan(2.05, 0.)
    observer.imu(2.1, 0., 0.)
    assert observer.scan(2.1, 0.)
    assert observer.estimate(2.1)['speed'] == 0.


def test_inconsistent_scan_jumps_cannot_reacquire_expired_velocity():
    observer = initialized(4.)
    for t in np.arange(1.05, 2.01, .05):
        observer.imu(float(t), 0., 0.)
    for t, speed in ((2., 0.), (2.05, 2.), (2.1, 0.), (2.15, 2.)):
        if t > observer.time:
            observer.imu(t, 0., 0.)
        assert not observer.scan(t, speed)
    assert observer.estimate(2.15) is None


def test_imu_supported_positive_wheels_recover_speed_without_weak_scan_feedback():
    observer = initialized(7.)
    for t in np.arange(1.025, 1.801, .025):
        t = float(t)
        observer.imu(t, 2., 0.)
        # Weak scan motion must not lock out independently supported wheels.
        observer.scan(t-.025, 6., condition=350.)
        observer.wheel(t, 9.+2.*(t-1.-.05))
    estimate = observer.estimate(1.8)
    assert estimate is not None and abs(estimate['speed']-10.6) < .1
    assert observer.wheel_reanchors >= 1


def test_spin_up_inconsistent_with_imu_cannot_override_speed():
    observer = initialized(3.)
    for t in np.arange(1.05, 1.501, .05):
        t = float(t)
        observer.imu(t, 0., 0.)
        observer.wheel(t, 3.+10.*(t-1.))
    assert observer.wheel_reanchors == 0
    assert observer.speed < 3.5


def test_recorded_curve_exit_agreement_recovers_instead_of_freezing_at_2p7():
    # Existing run 20261101T023311: these are recorded aligned sensor averages,
    # not ground truth. A 0.79 rad/s turn defeated the straight-only recovery.
    observer = initialized(2.7)
    for t in np.arange(1.025, 1.226, .025):
        observer.imu(float(t), 0., .793827)
    assert observer.scan(1.175, 4.540836244972499, condition=298.8992082743795,
                         wheel_speed=4.749631409091017)
    estimate = observer.estimate(1.225)
    assert estimate is not None and 4.5 < estimate['speed'] < 4.7


def test_turning_acceleration_is_integrated_between_independent_anchors():
    observer = LongitudinalVelocity()
    observer.imu(1., 3.92, 1.)
    observer.scan(1., 3.)
    for t in (1.025, 1.05, 1.075, 1.1):
        observer.imu(t, 3.92, 1.)  # 4 m/s2 at axle, -r^2*x at IMU.
    estimate = observer.estimate(1.1)
    assert estimate is not None and 3.35 < estimate['speed'] < 3.45


def test_locked_wheel_zero_cannot_corroborate_a_low_scan_speed():
    observer = initialized(5.)
    observer.imu(1.05, -5., 1.)
    assert not observer.scan(1.025, 0., condition=300., wheel_speed=0.)
    assert observer.speed > 4.5


def test_recorded_third_turn_braking_keeps_speed_updates_and_recovers_after_imu_spike():
    recording = json.loads(gzip.decompress((Path(__file__).parent/'fixtures'/
        'curve_braking_20261101.json.gz').read_bytes()))
    observer = LongitudinalVelocity()
    estimates, unavailable = [], []
    for row in recording['events']:
        t = row['stamp_s']
        if row['stream'] == 'imu':
            observer.imu(t, row['acceleration'], row['yaw_rate'])
        elif row['stream'] == 'wheel':
            observer.wheel(t, row['speed'])
        else:
            observer.scan(t, row['speed'], row['condition'], row['wheel_speed'])
        if row['stream'] == 'imu' and 25.1 < t < 27.4:
            estimate = observer.estimate(t)
            if estimate is None:
                unavailable.append(t)
            else:
                estimates.append([t, estimate['speed']])
    estimates = np.asarray(estimates)
    assert len(estimates) > 60 and len(unavailable) <= 2
    # Evaluation is held out of the observer and only used for this comparison.
    evaluation = np.asarray(recording['evaluation_only'])
    actual = np.interp(estimates[:, 0], evaluation[:, 0], evaluation[:, 1])
    moving = actual > .5
    assert np.sqrt(np.mean((estimates[moving, 1]-actual[moving])**2)) < .4
    assert max(estimates[estimates[:, 0] > 26., 1]) < .1
    assert not observer.lost and observer.estimate(observer.time)['speed'] < .1


def test_reverse_or_future_samples_do_not_change_the_estimate():
    observer = initialized()
    before = observer.speed
    assert not observer.imu(.9, 10., 0.)
    assert not observer.wheel(2., 0.)
    assert observer.speed == before


def test_delayed_averaged_wheel_velocity_is_compared_at_its_midpoint():
    observer = initialized(0.)
    for t in np.arange(1.05, 1.61, .05):
        observer.imu(float(t), 2., 0.)
        observer.wheel(float(t), max(0., 2*(t-1.-.05)))
    assert observer.rejected_wheels == 0
    estimate = observer.estimate(1.6)
    assert estimate is not None and 1.05 < estimate['speed'] < 1.3


def test_recent_motion_history_supports_distance_and_never_uses_future_imu():
    observer = initialized(2.)
    for t in (1.05, 1.1, 1.15):
        observer.imu(t, 0., 0.)
        observer.wheel(t, 2.)
    assert abs(observer.displacement(1., 1.1)-.2) < 1e-8
    assert observer.estimate(1.) is None  # Does not rewind a current estimate.
