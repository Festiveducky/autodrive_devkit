"""Finite range bounds with an explicit flag for censored LiDAR measurements."""

from dataclasses import dataclass

import numpy as np


@dataclass
class RangeObservations:
    distance_m: np.ndarray
    beyond_range: np.ndarray
    valid: np.ndarray


def bounded_ranges(ranges, range_min, range_max):
    """No return means clear through max range, with no occupied endpoint.

    Unknown/invalid measurements remain invalid, rather than becoming open rays.
    A finite hit exactly at max range remains a hit; +inf is a censored bound.
    """
    if not np.isfinite([range_min, range_max]).all() or not 0 <= range_min < range_max:
        raise ValueError('invalid LiDAR range limits')
    values = np.asarray(ranges, dtype=float)
    finite = np.isfinite(values)
    beyond = np.isposinf(values) | (finite & (values > range_max))
    valid = beyond | (finite & (values >= range_min))
    distance = np.where(valid, np.minimum(values, range_max), 0.)
    return RangeObservations(distance, beyond, valid)
