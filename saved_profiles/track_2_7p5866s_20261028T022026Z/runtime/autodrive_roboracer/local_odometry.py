"""Planar scan matching and raw-encoder calibration, independent of ROS."""

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np
from scipy.spatial import cKDTree


def rotation(angle):
    """Return the planar rotation mapping current coordinates to previous ones."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def compose(a, b):
    """Compose SE(2) transforms represented by x, y, yaw."""
    return np.r_[a[:2] + rotation(a[2]) @ b[:2], a[2] + b[2]]


def inverse(a):
    """Invert a planar rigid transform."""
    return np.r_[-rotation(-a[2]) @ a[:2], -a[2]]


def body_motion(lidar_motion, mount):
    """Remove the sensor lever arm and mounting yaw from scan motion."""
    return compose(compose(mount, lidar_motion), inverse(mount))


def sensor_motion(base_motion, mount):
    """Predict LiDAR motion from rear-axle motion."""
    return compose(compose(inverse(mount), base_motion), mount)


def motion_velocity(motion, dt):
    """Use the SE(2) logarithm to recover average body-frame twist."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError('dt must be positive and finite')
    yaw = motion[2]
    if abs(yaw) < 1e-7:
        matrix = np.eye(2)
    else:
        a, b = math.sin(yaw) / yaw, (1 - math.cos(yaw)) / yaw
        matrix = np.array([[a, -b], [b, a]])
    return np.r_[np.linalg.solve(matrix, motion[:2]), yaw] / dt


def integrate_pose(pose, covariance, motion, motion_covariance):
    """Accumulate metric scan displacement and its planar first-order uncertainty."""
    theta, dx, dy = pose[2], motion[0], motion[1]
    f = np.eye(3)
    f[0, 2] = -math.sin(theta) * dx - math.cos(theta) * dy
    f[1, 2] = math.cos(theta) * dx - math.sin(theta) * dy
    g = np.eye(3)
    g[:2, :2] = rotation(theta)
    return compose(pose, motion), f @ covariance @ f.T + g @ motion_covariance @ g.T


def scan_points(ranges, angle_min, increment, range_min, range_max, stride=3):
    """Use finite physical returns; no-return rays do not create artificial walls."""
    geometry = (angle_min, increment, range_min, range_max)
    if (stride < 1 or not all(math.isfinite(v) for v in geometry)
            or increment <= 0 or not 0 < range_min < range_max):
        raise ValueError('invalid scan geometry')
    distances = np.asarray(ranges, dtype=float)[::stride]
    angles = angle_min + np.arange(len(distances)) * stride * increment
    valid = np.isfinite(distances) & (distances >= range_min) & (distances < range_max)
    x = distances[valid] * np.cos(angles[valid])
    y = distances[valid] * np.sin(angles[valid])
    return np.column_stack((x, y))


@dataclass
class MatchResult:
    """A rejected result must never become an EKF measurement."""

    valid: bool = False
    reason: str = 'not matched'
    motion: np.ndarray = field(default_factory=lambda: np.zeros(3))
    covariance: np.ndarray = field(default_factory=lambda: np.eye(3) * 1e6)
    residual_m: float = 0.0
    raw_residual_m: float = 0.0
    overlap: float = 0.0
    condition: float = 1e12
    correspondences: int = 0
    partial_geometry: bool = False
    normal_diversity: float = 1.0
    at_search_bound: bool = False


class PointToLineMatcher:
    """Robust local ICP with overlap, observability, and residual gates."""

    def __init__(self, max_correspondence=0.45, max_residual=0.04,
                 min_points=35, min_overlap=0.4, max_condition=1e5):
        values = (max_correspondence, max_residual, min_overlap, max_condition)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('matcher thresholds must be positive and finite')
        if min_points < 6 or min_overlap > 1:
            raise ValueError('invalid correspondence requirements')
        self.max_correspondence = max_correspondence
        self.max_residual = max_residual
        self.min_points = min_points
        self.min_overlap = min_overlap
        self.max_condition = max_condition

    def match(self, previous, current, initial=None, allow_partial=False):
        """Fit T_previous_current; parallel walls alone do not constrain forward motion."""
        previous, current = np.asarray(previous), np.asarray(current)
        result = MatchResult()
        if (previous.ndim != 2 or current.ndim != 2
                or previous.shape[1] != 2 or current.shape[1] != 2
                or len(previous) < self.min_points or len(current) < self.min_points
                or not np.isfinite(previous).all() or not np.isfinite(current).all()):
            result.reason = 'insufficient finite scan points'
            return result
        # Adjacent-beam tangents skip discontinuities between unrelated surfaces.
        tangent = previous[2:] - previous[:-2]
        lengths = np.linalg.norm(tangent, axis=1)
        usable = (lengths > 0.008) & (lengths < 0.5)
        target = previous
        normal = np.zeros_like(previous)
        normal[1:-1][usable] = np.column_stack(
            (-tangent[usable, 1], tangent[usable, 0])) / lengths[usable, None]
        valid_normal = np.r_[False, usable, False]
        if np.count_nonzero(usable) < self.min_points:
            result.reason = 'insufficient continuous surface normals'
            return result
        tree = cKDTree(target)
        motion = np.zeros(3) if initial is None else np.array(initial, dtype=float)
        if motion.shape != (3,) or not np.isfinite(motion).all():
            result.reason = 'invalid initial motion'
            return result
        for _ in range(25):
            rotated = current @ rotation(motion[2]).T
            transformed = rotated + motion[:2]
            distance, index = tree.query(transformed)
            good = (distance < self.max_correspondence) & valid_normal[index]
            if np.count_nonzero(good) < self.min_points:
                result.reason = 'insufficient overlap'
                return result
            n = normal[index[good]]
            residual = np.sum(n * (transformed[good] - target[index[good]]), axis=1)
            jacobian = np.column_stack((n, -n[:, 0] * rotated[good, 1]
                                        + n[:, 1] * rotated[good, 0]))
            weights = np.minimum(1.0, 0.025 / np.maximum(np.abs(residual), 1e-9))
            hessian = jacobian.T @ (weights[:, None] * jacobian)
            eigenvalues, eigenvectors = np.linalg.eigh(hessian)
            condition = eigenvalues[-1] / max(eigenvalues[0], 1e-12)
            if eigenvalues[0] < 1e-7 or condition > self.max_condition:
                observable = eigenvalues > max(1e-7, eigenvalues[-1]/self.max_condition)
                if not allow_partial or initial is None or observable.sum() < 2:
                    result.reason = 'degenerate scan geometry'
                    result.condition = float(condition)
                    return result
                # The wheel/gyro seed carries the unobservable corridor direction.
                # Fit only observed modes; never claim LiDAR measured forward travel.
                basis = eigenvectors[:, observable]
                step = -basis @ ((basis.T @ jacobian.T @ (weights*residual))
                                 / eigenvalues[observable])
                result.partial_geometry = True
            else:
                step = np.linalg.solve(hessian, -jacobian.T @ (weights * residual))
            if np.linalg.norm(step[:2]) > 0.3 or abs(step[2]) > 0.15:
                result.reason = 'unstable scan correction'
                return result
            motion += step
            if np.linalg.norm(step) < 1e-5:
                break
        # Recompute diagnostics at the final solution, not the previous iterate.
        rotated = current @ rotation(motion[2]).T
        transformed = rotated + motion[:2]
        distance, index = tree.query(transformed)
        good = (distance < self.max_correspondence) & valid_normal[index]
        n = normal[index[good]]
        residual = np.sum(n * (transformed[good] - target[index[good]]), axis=1)
        result.correspondences = int(np.count_nonzero(good))
        result.overlap = float(np.mean(good))
        result.residual_m = float(np.sqrt(np.mean(residual ** 2)))
        result.condition = float(condition)
        if result.overlap < self.min_overlap or result.residual_m > self.max_residual:
            result.reason = 'overlap or residual quality gate'
            return result
        result.valid = True
        result.reason = 'accepted partial geometry' if result.partial_geometry else 'accepted'
        result.motion = motion
        variance = max(0.002 ** 2, float(np.mean(residual ** 2)))
        if result.partial_geometry:
            # High uncertainty in unobserved modes, unlike a normal scan constraint.
            variances = np.full(3, .05**2)
            observable = eigenvalues > max(1e-7, eigenvalues[-1]/self.max_condition)
            variances[observable] = variance/eigenvalues[observable]
            result.covariance = (eigenvectors*variances) @ eigenvectors.T
        else:
            result.covariance = np.linalg.inv(hessian) * variance
        return result


class TimedBuffer:
    """Bounded timestamped samples with small, explicit endpoint extrapolation."""

    def __init__(self, maxlen=2000):
        self.samples = deque(maxlen=maxlen)

    def add(self, stamp, value):
        if not math.isfinite(stamp) or not np.isfinite(value).all():
            return False
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        self.samples.append((stamp, np.asarray(value, dtype=float)))
        return True

    def at(self, stamp, extrapolation=0.03):
        if not self.samples or stamp < self.samples[0][0] - extrapolation:
            return None
        if stamp > self.samples[-1][0] + extrapolation:
            return None
        times = np.array([s[0] for s in self.samples])
        index = int(np.searchsorted(times, stamp))
        if index == 0:
            return self.samples[0][1].copy()
        if index == len(times):
            return self.samples[-1][1].copy()
        a, b = self.samples[index - 1], self.samples[index]
        fraction = (stamp - a[0]) / (b[0] - a[0])
        return a[1] + fraction * (b[1] - a[1])

    def integral(self, start, end, max_gap=0.25):
        """Integrate gyro rate with trapezoids; do not bridge large sensor gaps."""
        a, b = self.at(start), self.at(end)
        if a is None or b is None or end <= start:
            return None
        middle = [(t, v) for t, v in self.samples if start < t < end]
        values = [(start, a)] + middle + [(end, b)]
        if any(right[0] - left[0] > max_gap for left, right in zip(values, values[1:])):
            return None
        return sum((right[0] - left[0]) * (right[1] + left[1]) / 2
                   for left, right in zip(values, values[1:]))


class WheelTracker:
    """Track raw wheel positions without assuming radians or a gear ratio."""

    def __init__(self):
        self.history = {key: TimedBuffer() for key in ('left', 'right')}
        self.rates = {}
        self.last_pair = -math.inf

    def observe(self, key, stamp, raw):
        """Return paired raw rate only after both new, nearly simultaneous samples."""
        buffer = self.history[key]
        previous = buffer.samples[-1] if buffer.samples else None
        if not buffer.add(stamp, raw):
            return None
        if previous:
            dt = stamp - previous[0]
            if 0.001 <= dt <= 0.3:
                self.rates[key] = (stamp, (raw - float(previous[1])) / dt)
            else:
                self.rates.pop(key, None)
        if len(self.rates) != 2:
            return None
        left, right = self.rates['left'], self.rates['right']
        paired_stamp = min(left[0], right[0])
        if abs(left[0] - right[0]) > 0.02 or paired_stamp <= self.last_pair:
            return None
        self.last_pair = paired_stamp
        return paired_stamp, (left[1] + right[1]) / 2

    def position(self, stamp):
        values = [buffer.at(stamp) for buffer in self.history.values()]
        return None if any(v is None for v in values) else float(sum(values) / 2)


def aligned_motion_speeds(wheels, poses, scale, stamp, window=.1, maximum_age=.2):
    """Compare encoder and scan displacement over the SAME physical-time window.

    A packet-level zero scan increment is not a zero average wheel speed. Missing
    brackets produce no comparison, not a fabricated stationary observation.
    """
    if scale is None or not poses.samples:
        return None
    end = min(stamp, poses.samples[-1][0])
    start = end-window
    if stamp-end > maximum_age:
        return None
    a, b = poses.at(start, extrapolation=0), poses.at(end, extrapolation=0)
    pairs = [(history.at(start, extrapolation=0), history.at(end, extrapolation=0))
             for history in wheels.history.values()]
    if a is None or b is None or any(x is None or y is None for x, y in pairs):
        return None
    wheel_speed = float(sum(y-x for x, y in pairs)/len(pairs))*scale/window
    scan_speed = float(motion_velocity(compose(inverse(a), b), window)[0])
    return wheel_speed, scan_speed


class EncoderScale:
    """Robust metric calibration from LiDAR displacement, never simulator pose."""

    def __init__(self, configured_scale=0.0, refine_restored=True):
        if not math.isfinite(configured_scale) or configured_scale < 0:
            raise ValueError('meters_per_encoder_unit must be finite and nonnegative')
        self.scale = configured_scale or None
        self.configured = configured_scale > 0
        self.refine_restored = bool(refine_restored)
        self.window = deque()
        self.candidates = deque(maxlen=60)
        self.relative_spread = None
        self.restored_scale = None
        self.candidate_accepted = False

    def observe(self, dt, raw_delta, motion):
        """Fit only steady forward segments; uncertain scale stays unavailable."""
        if self.configured or (self.restored_scale is not None and not self.refine_restored):
            return
        if (not 0 < dt < 0.3 or not math.isfinite(raw_delta)
                or abs(motion[2]) > 0.035 or abs(motion[1]) > 0.03
                or motion[0] < -0.002 or raw_delta < 0):
            self.window.clear()
            return
        self.window.append((dt, raw_delta, motion[0]))
        while sum(v[0] for v in self.window) > 1.2:
            self.window.popleft()
        if sum(v[0] for v in self.window) < 0.8:
            return
        raw = sum(v[1] for v in self.window)
        distance = sum(v[2] for v in self.window)
        if raw <= 0 or distance < 0.1:
            return
        candidate = distance / raw
        if not 1e-5 < candidate < 1:
            return
        self.candidates.append(candidate)
        if len(self.candidates) < 10:
            return
        data = np.array(self.candidates)
        median = float(np.median(data))
        self.relative_spread = float(np.median(np.abs(data - median)) / median)
        if self.restored_scale is not None:
            # A noisy/slipping window is evidence against its proposed update,
            # not evidence that a previously validated geometric conversion vanished.
            self.candidate_accepted = (self.relative_spread <= .05
                                       and abs(median/self.restored_scale-1) <= .10)
            if self.candidate_accepted:
                self.scale = median
            return
        if self.relative_spread < 0.15:
            self.scale = median
        else:
            self.scale = None

    def restore(self, calibration):
        """Restore sensor-only calibration; refinement follows the configured policy."""
        if self.configured:
            raise ValueError('choose configured encoder scale or a calibration file')
        value = calibration.get('meters_per_encoder_unit')
        spread = calibration.get('relative_median_spread')
        if (calibration.get('source') != 'lidar_only'
                or not isinstance(value, (int, float)) or not math.isfinite(value)
                or not 1e-5 < value < 1
                or not isinstance(spread, (int, float)) or not math.isfinite(spread)
                or not 0 <= spread <= .05):
            raise ValueError('encoder calibration must be LiDAR-derived with <=5% relative spread')
        self.scale, self.relative_spread = float(value), float(spread)
        self.restored_scale = self.scale


def twist_covariance(motion, covariance, mount, dt):
    """Propagate scan uncertainty through the lever arm and SE(2) logarithm."""
    derivative = np.empty((3, 3))
    for i in range(3):
        offset = np.zeros(3)
        offset[i] = 1e-5
        plus = motion_velocity(body_motion(motion + offset, mount), dt)
        minus = motion_velocity(body_motion(motion - offset, mount), dt)
        derivative[:, i] = (plus - minus) / 2e-5
    return derivative @ covariance @ derivative.T + np.diag([0.01, 0.01, 0.0001])
