"""Reject mapped-wall returns within the registration uncertainty of a scan."""

import math

import numpy as np
from scipy.spatial import cKDTree


def novel_returns(grid, points, origin, translation_tolerance=.22, yaw_tolerance=.03):
    """Endpoint-wall consistency, including range-amplified angular uncertainty.

    A yaw error eps displaces a return at range r by at most 2*r*sin(eps/2).
    This bound plus translation tolerance distinguishes known walls from returns
    inside mapped free space. It does not certify absence of obstacles hidden inside
    that uncertainty band. The caller must separately check localization and body
    clearance, and must not enlarge tolerances to hide poor localization.
    """
    if (not math.isfinite(translation_tolerance) or translation_tolerance <= 0
            or not math.isfinite(yaw_tolerance) or not 0 <= yaw_tolerance <= .1):
        raise ValueError('invalid scan registration tolerance')
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    origin = np.asarray(origin, dtype=float)
    if origin.shape != (2,) or not np.isfinite(origin).all() or not np.isfinite(points).all():
        raise ValueError('nonfinite obstacle geometry')
    distance = np.linalg.norm(points-origin, axis=1)
    uncertainty = translation_tolerance+2*distance*math.sin(yaw_tolerance/2)
    return points[grid.clearance(points) > uncertainty]


class ObstacleConfirmation:
    """Two distinct scans must corroborate a distant return in the route tube.

    Close returns bypass confirmation. Repeated control ticks using the same scan
    never count as independent evidence. The stopping preview must include the
    additional scan-confirmation latency.
    """

    def __init__(self, maximum_gap=.25, match_distance=.2, urgent_distance=.65):
        self.maximum_gap = maximum_gap
        self.match_distance, self.urgent_distance = match_distance, urgent_distance
        self.stamp, self.points, self.confirmed = None, np.empty((0, 2)), False

    def observe(self, stamp, points, origin):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        if self.stamp is not None and stamp == self.stamp:
            return self.confirmed
        close = bool(len(points) and np.min(np.linalg.norm(points-origin, axis=1))
                     <= self.urgent_distance)
        repeated = False
        if (self.stamp is not None and 0 < stamp-self.stamp <= self.maximum_gap
                and len(points) and len(self.points)):
            repeated = bool(np.min(cKDTree(self.points).query(points)[0]) <= self.match_distance)
        self.stamp, self.points, self.confirmed = stamp, points.copy(), close or repeated
        return self.confirmed
