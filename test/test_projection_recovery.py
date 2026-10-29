"""Recover bounded travel after a sensor interruption, otherwise fault explicitly."""
from collections import deque
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits, PathProjectionError
from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.ros_timing import sensor_stamp_fresh
from test_track_planning import circle


def tracker():
    route = RacingReference(circle(), SpeedLimits(maximum=6.))
    return SimpleNamespace(route=route, progress=1., config=MPCConfig(), recovering=False,
                           last_projection_stamp=10., last_projection_speed=5.,
                           projection_failure_since=None, backend='pure_pursuit', generation=3,
                           worker=SimpleNamespace(progress=1., generation=2, speed_samples=deque([5.])),
                           get_logger=lambda: Mock(), stop=Mock())


def test_timestamp_roundoff_remains_fresh_but_real_future_or_stale_data_does_not():
    now = 24.8605
    assert sensor_stamp_fresh(now, np.nextafter(now, math.inf), .3)
    assert not sensor_stamp_fresh(now, now+.001, .3)
    assert not sensor_stamp_fresh(now, now-.301, .3)
    assert not sensor_stamp_fresh(now, None, .3)


def test_safe_coasted_travel_can_be_reacquired_and_worker_is_synchronized():
    node = tracker()
    xy, yaw, _, _ = node.route.at(3.2)
    with pytest.raises(PathProjectionError):
        node.route.project(xy, yaw, node.progress)
    s, error, heading = NMPCTrackerNode.project_current(node, xy, yaw, 10.6, 3.5)
    assert s == pytest.approx(3.2, abs=.04)
    assert error < .04 and abs(heading) < .04
    assert node.worker.progress == s and node.worker.generation == node.generation
    assert not node.worker.speed_samples
    assert node.last_projection_stamp == 10.6 and node.projection_failure_since is None


@pytest.mark.parametrize('elapsed,recovering,phase,yaw_offset', [(.1, False, 3.2, 0.),
                           (.6, True, 3.2, 0.), (1.1, False, 3.2, 0.),
                           (.6, False, 7., 0.), (.6, False, 3.2, math.pi)])
def test_reacquisition_refuses_jumps_stale_poses_and_wrong_heading(elapsed, recovering, phase, yaw_offset):
    node = tracker()
    node.recovering = recovering
    xy, yaw, _, _ = node.route.at(phase)
    with pytest.raises(PathProjectionError):
        NMPCTrackerNode.project_current(node, xy, yaw+yaw_offset, 10.+elapsed, 3.5)
    assert node.worker.progress == 1.


def test_persistent_projection_failure_latches_a_fault_instead_of_waiting_forever():
    node = tracker()
    NMPCTrackerNode.projection_failed(node, 10., 'test rejection')
    NMPCTrackerNode.projection_failed(node, 10.9, 'test rejection')
    node.stop.assert_not_called()
    NMPCTrackerNode.projection_failed(node, 11., 'test rejection')
    assert 'path projection unavailable' in node.stop.call_args.args[0]
