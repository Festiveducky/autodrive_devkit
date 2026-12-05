"""EKF propagation must not inherit scan/pose feedback or bridge sensor gaps."""
import numpy as np
import importlib.util
from types import SimpleNamespace
import pytest
from autodrive_roboracer.localization_motion import EKFMotionPrior, racing_ekf_parameters


def test_fused_velocity_carries_long_corridor_motion_without_scan_position():
    prior = EKFMotionPrior()
    for stamp in np.arange(1., 3.001, .02):
        assert prior.observe(float(stamp), [10., 0., 0.])
    np.testing.assert_allclose(prior.at(3.), [20., 0., 0.], atol=1e-10)
    assert prior.at(3.2) is None


def test_constant_turn_uses_body_velocity_at_scan_time():
    prior = EKFMotionPrior()
    for stamp in np.arange(1., 2.001, .02):
        prior.observe(float(stamp), [4., 0., 1.])
    np.testing.assert_allclose(prior.at(2.), [4*np.sin(1.), 4*(1-np.cos(1.)), 1.], atol=1e-10)
    assert not prior.observe(1.5, [4., 0., 1.])


def test_gap_is_not_interpolated_as_measured_motion():
    prior = EKFMotionPrior()
    prior.observe(1., [8., 0., 0.])
    prior.observe(1.05, [8., 0., 0.])
    prior.observe(1.5, [8., 0., 0.])
    assert prior.at(1.3) is None
    assert not prior.observe(1.6, [float('nan'), 0., 0.])


def test_racing_ekf_fuses_corrected_motion_once_and_does_not_rewind_scan_poses():
    original = dict(odom0='/scan_pose', odom0_config=[True]*15, odom0_queue_size=10,
                    twist0='/raw_wheel', process_noise_covariance=[0.]*225,
                    smooth_lagged_data=True)
    revised = racing_ekf_parameters(original)
    assert revised['twist0'] == '/local_odometry/longitudinal_twist'
    assert not any(key.startswith('odom0') for key in revised)
    assert revised['frequency'] == 50. and not revised['smooth_lagged_data']
    assert revised['process_noise_covariance'][96] == .5
    assert original['smooth_lagged_data']  # Legacy/frozen configuration preserved.


@pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')
def test_map_prior_consumes_fused_twist_and_ignores_revised_ekf_position():
    from nav_msgs.msg import Odometry
    from autodrive_roboracer.map_localization_node import MapLocalizationNode
    node = SimpleNamespace(use_ekf_motion_prior=True, fused_motion=EKFMotionPrior())
    for t, position in ((1., 0.), (1.05, 10.)):
        msg = Odometry()
        msg.child_frame_id = 'roboracer_1'
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = round((t-int(t))*1e9)
        msg.pose.pose.position.x = position
        msg.twist.twist.linear.x = 8.
        MapLocalizationNode.on_fused_motion(node, msg)
    np.testing.assert_allclose(node.fused_motion.at(1.05), [.4, 0., 0.], atol=1e-10)


@pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')
def test_controller_propagates_map_pose_with_fused_speed_in_ekf_mode():
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from autodrive_roboracer.local_odometry import TimedBuffer
    from autodrive_roboracer.nonlinear_mpc import MPCConfig
    from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
    pose = PoseWithCovarianceStamped()
    pose.header.stamp.sec = 1
    pose.pose.pose.orientation.w = 1.
    wheels, observer, fused, steering = [TimedBuffer() for _ in range(4)]
    for t in (.95, 1., 1.05, 1.1):
        wheels.add(t, 7.)
        observer.add(t, 7.)
        fused.add(t, 9.)
        steering.add(t, 0.)
    node = SimpleNamespace(map_pose=pose, config=MPCConfig(), wheel_samples=wheels,
        longitudinal_samples=observer, fused_speed_samples=fused,
        use_imu_speed_observer=True, use_ekf_motion=True,
        steering_samples=steering, command_history=[],
        pose_values=NMPCTrackerNode.pose_values,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1100000000)))
    state = NMPCTrackerNode.matched_state(node)
    assert node.motion_source == 'ekf_wheel_imu' and state[3] == 9.
    assert abs(state[0]-node.config.lr-.9) < 1e-10
    # No further map correction: fresh EKF/steering data continue the pose,
    # instead of expiring the original anchor after 0.9 seconds.
    node.race_completion_mode = True
    clock = [1.1]
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=round(clock[0]*1e9)))
    for t in np.arange(1.1, 3.01, .05):
        clock[0] = float(t)
        fused.add(float(t), 9.)
        steering.add(float(t), 0.)
        state = NMPCTrackerNode.matched_state(node)
    assert abs(state[0]-node.config.lr-18.) < 1e-8
    assert not node.recovering


@pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')
def test_completion_mode_has_no_predicted_obstacle_stop():
    from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
    node = SimpleNamespace(race_completion_mode=True, lidar_obstacle_guard=True)
    assert NMPCTrackerNode.obstacle_reason(node, None) is None


@pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')
def test_completion_mode_does_not_stop_for_old_map_anchor_but_requires_fresh_motion():
    import time
    from autodrive_roboracer.local_odometry import TimedBuffer
    from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
    now = time.monotonic()
    motion = TimedBuffer()
    motion.add(5., 8.)
    node = SimpleNamespace(race_completion_mode=True, state_source='map_pose',
        config=SimpleNamespace(sensor_timeout=.3), scan_time=now, steer_time=now,
        fused_speed_samples=motion, map_pose_time=now-30.,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=5000000000)))
    assert NMPCTrackerNode.input_health(node) is None
    motion.samples.clear()
    assert NMPCTrackerNode.input_health(node) == 'fresh EKF motion unavailable'
