"""Transport supervision uses steady time even when physics time slows or pauses."""

from rclpy.clock import Clock, ClockType


def wall_timer(node, period, callback):
    return node.create_timer(period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))
