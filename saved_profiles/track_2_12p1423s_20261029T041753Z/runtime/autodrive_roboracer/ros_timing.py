"""Transport supervision uses steady time even when physics time slows or pauses."""

from rclpy.clock import Clock, ClockType
import math


def sensor_stamp_fresh(now, stamp, maximum_age):
    """Allow float conversion roundoff, while rejecting genuinely future samples."""
    return (stamp is not None and math.isfinite(now) and math.isfinite(stamp)
            and -1e-6 <= now-stamp <= maximum_age)


def wall_timer(node, period, callback):
    return node.create_timer(period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))
