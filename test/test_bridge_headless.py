"""Headless transport skips image decoding and wheel TF while retaining sensor/command flow."""

import base64
import gzip
import importlib.util
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires bridge ROS dependencies')
class HeadlessBridgeTests(unittest.TestCase):
    def test_simulation_packet_gives_every_sensor_one_shared_timestamp(self):
        from builtin_interfaces.msg import Time
        from autodrive_roboracer import autodrive_bridge as module
        from autodrive_roboracer.simulator_clock import SimulatorClock
        node, publisher = Mock(), Mock()
        node.get_parameter.return_value.value = True
        with patch.multiple(module, autodrive_bridge=node, clock_publisher=publisher,
                            simulator_time=SimulatorClock(), packet_stamp=None, create=True):
            data = {'V1 Lap Count': '0', 'V1 Lap Time': '2.125', 'V1 Last Lap Time': '0'}
            self.assertTrue(module.prepare_packet_clock(data))
            self.assertEqual(module.sensor_stamp(), Time(sec=3, nanosec=125000000))
            node.get_clock.assert_not_called()
            self.assertFalse(module.prepare_packet_clock(data))
            self.assertEqual(publisher.publish.call_count, 2)

    def test_camera_payload_is_not_decoded_when_disabled(self):
        from autodrive_roboracer import autodrive_bridge as module
        data = {'V1 Throttle': '0', 'V1 Steering': '0', 'V1 Encoder Angles': '0 0',
                'V1 Position': '0 0 0', 'V1 Orientation Quaternion': '0 0 0 1',
                'V1 Angular Velocity': '0 0 0', 'V1 Linear Acceleration': '0 0 0',
                'V1 Linear Velocity': '0 0 0', 'V1 LIDAR Scan Rate': '10',
                'V1 LIDAR Range Array': base64.b64encode(gzip.compress(b'1\n2\n')).decode(),
                'V1 Front Camera Image': 'deliberately invalid; must not decode',
                'V1 Lap Count': '0', 'V1 Lap Time': '0', 'V1 Last Lap Time': '0',
                'V1 Best Lap Time': '0', 'V1 Collisions': '0'}
        node = Mock()
        node.get_parameter.return_value = SimpleNamespace(value=False)
        names = ('publish_actuator_feedbacks', 'publish_encoder_data', 'publish_ips_data',
                 'publish_imu_data', 'publish_odometery_data', 'broadcast_transforms',
                 'publish_lidar_scan', 'publish_camera_images', 'publish_lap_count_data',
                 'publish_lap_time_data', 'publish_last_lap_time_data',
                 'publish_best_lap_time_data', 'publish_collision_count_data')
        mocks = {name: Mock() for name in names}
        safety = Mock()
        safety.snapshot.return_value = {'throttle': 0., 'steering': 0.}
        lap_publisher = Mock()
        with patch.multiple(module, autodrive=module.AutoDRIVE(), autodrive_bridge=node,
                            command_safety=safety, transform_broadcaster=Mock(),
                            publishers={'pub_lap_state': lap_publisher},
                            sensor_stamp=lambda: module.Time(sec=1),
                            sio=Mock(), create=True, **mocks), \
                patch.object(module.Image, 'open') as image:
            module.bridge('test', data)
            image.assert_not_called()
            mocks['publish_camera_images'].assert_not_called()
            mocks['publish_lidar_scan'].assert_called_once()
            mocks['publish_imu_data'].assert_called_once()
            safety.snapshot.assert_called_once()
            module.sio.emit.assert_called_once()
            telemetry = json.loads(lap_publisher.publish.call_args.args[0].data)
            self.assertEqual(telemetry['lap_count'], 0)
            self.assertEqual(telemetry['collision_count'], 0)
            self.assertEqual(telemetry['stamp_s'], 1.)

    def test_visual_tf_can_be_disabled_without_world_tf(self):
        from autodrive_roboracer import autodrive_bridge as module
        node, broadcaster = Mock(), Mock()
        node.get_parameter.return_value = SimpleNamespace(value=False)
        with patch.object(module, 'autodrive_bridge', node, create=True):
            module.broadcast_transforms(broadcaster, module.AutoDRIVE())
        broadcaster.sendTransform.assert_not_called()

    def test_default_visual_tf_path_keeps_six_wheel_frames(self):
        from autodrive_roboracer import autodrive_bridge as module
        node, broadcaster = Mock(), Mock()
        node.get_parameter.side_effect = lambda name: SimpleNamespace(
            value=name == 'publish_wheel_tf')
        with patch.object(module, 'autodrive_bridge', node, create=True), \
                patch.object(module, 'create_tf_msg', side_effect=lambda child, *args: child):
            module.broadcast_transforms(broadcaster, module.AutoDRIVE())
        self.assertEqual(len(broadcaster.sendTransform.call_args.args[0]), 6)
