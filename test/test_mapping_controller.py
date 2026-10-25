"""Speed envelope, feedback, saturation, and fail-stop behavior."""

import math
import unittest
from collections import deque

from autodrive_roboracer.mapping_controller import SpeedController, SpeedConfig, conservative_scan
from types import SimpleNamespace


class SpeedTests(unittest.TestCase):
    def test_angular_pooling_preserves_narrow_obstacles_and_invalid_beams(self):
        scan = SimpleNamespace(ranges=[5, .2, 5, math.inf, math.nan, 5],
                               angle_min=-1, angle_increment=.1, range_min=.06, range_max=10)
        pooled = conservative_scan(scan)
        self.assertEqual(pooled.ranges, [.2, 0])
        self.assertAlmostEqual(pooled.angle_min, -.9)
        self.assertAlmostEqual(pooled.angle_increment, .3)

    def test_acceleration_limit_and_speed_cap(self):
        controller = SpeedController()
        for i in range(100):
            throttle, reference = controller.step(0, 0, 10, .05)
            self.assertLessEqual(reference, min(1.5, (i + 1) * .03) + 1e-12)
            self.assertLessEqual(throttle, .30)
        self.assertAlmostEqual(reference, 1.5)

    def test_overspeed_coasts_and_resets_integral(self):
        controller = SpeedController()
        controller.integral = .5
        throttle, _ = controller.step(1, 0, 10, .05)
        self.assertEqual(throttle, 0)
        self.assertEqual(controller.integral, 0)

    def test_blocked_and_nonfinite_stop(self):
        for speed, clearance, healthy in ((0, .3, True), (math.nan, 10, True), (0, 10, False)):
            throttle, reference = SpeedController().step(speed, 0, clearance, .05, healthy)
            self.assertEqual((throttle, reference), (0, 0))

    def test_curvature_and_stopping_envelopes(self):
        controller = SpeedController(SpeedConfig(target_speed=1.0))
        for _ in range(100):
            _, reference = controller.step(.2, 1, 10, .05)
        self.assertLess(reference, .6)
        for _ in range(100):
            _, reference = controller.step(.2, 0, .5, .05)
        self.assertEqual(reference, 0)

    def test_feedback_corrects_same_reference(self):
        slow, fast = SpeedController(), SpeedController()
        slow.reference = fast.reference = .5
        slow.previous_throttle = fast.previous_throttle = .1
        self.assertGreater(slow.step(.2, 0, 10, .05)[0], fast.step(.5, 0, 10, .05)[0])

    def test_closed_loop_with_simple_drag_plant(self):
        controller, speed = SpeedController(), 0.0
        for _ in range(1200):
            throttle, _ = controller.step(speed, 0, 10, .05)
            speed = max(0.0, speed + .05 * (4.06 * throttle - .635 * speed - .075))
        self.assertAlmostEqual(speed, 1.5, delta=.03)

    def test_recovery_uses_actual_rolling_speed(self):
        controller = SpeedController()
        controller.reset(.7)
        _, reference = controller.step(.7, 0, 10, .05)
        self.assertAlmostEqual(reference, .73)

    def test_negative_integral_can_recover_from_zero_output(self):
        controller = SpeedController()
        controller.integral = -3.
        outputs = [controller.step(0, 0, 10, .05)[0] for _ in range(100)]
        self.assertGreater(max(outputs), .01)

    def test_throttle_rise_and_fast_plant_with_sensor_delay(self):
        controller, speed, peak, previous = SpeedController(), 0., 0., 0.
        delayed = deque([0.] * 4)
        tail = []
        for i in range(1200):
            measured = delayed.popleft()
            throttle, _ = controller.step(measured, 0, 10, .05)
            self.assertLessEqual(throttle - previous, .035*.05 + 1e-12)
            previous = throttle
            speed = max(0., speed + .05*(28*throttle - 1.2*speed))
            delayed.append(speed)
            peak = max(peak, speed)
            if i > 1100:
                tail.append(abs(speed - 1.5))
        self.assertLess(peak, 1.95)
        self.assertLess(sum(tail) / len(tail), .2)

    def test_invalid_configuration(self):
        with self.assertRaises(ValueError):
            SpeedConfig(coast_deceleration=0)


if __name__ == '__main__':
    unittest.main()
