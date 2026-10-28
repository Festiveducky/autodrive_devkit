"""Map-frame track corridors, periodic paths, and conservative footprint checks."""

from dataclasses import dataclass
import hashlib
import math
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.interpolate import CubicSpline, splprep, splev
from scipy.spatial import cKDTree
from skimage.measure import find_contours
import yaml
import time

from autodrive_roboracer.planning_diagnostics import announce, validation_details


@dataclass
class PlanningConfig:
    """Geometry in meters/radians; uncertainty is additional to physical body size."""

    sample_spacing: float = .15
    smoothing: float = .035
    body_front: float = .40
    body_rear: float = .12
    body_half_width: float = .14
    safety_margin: float = .06
    localization_margin: float = .10
    wheelbase: float = .33
    max_steering_angle: float = .52
    validation_spacing: float = .02
    footprint_spacing: float = .025
    max_iterations: int = 25
    trust_region: float = .08

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('planning parameters must be positive and finite')
        if self.max_steering_angle >= math.pi / 2 or self.max_iterations < 1:
            raise ValueError('invalid steering or iteration limit')

    @property
    def curvature_limit(self):
        return math.tan(self.max_steering_angle) / self.wheelbase

    @property
    def clearance_required(self):
        # Bound unsampled motion and unsampled interior footprint points.
        radius = math.hypot(self.body_front, self.body_half_width)
        return (self.safety_margin + self.localization_margin
                + self.footprint_spacing / math.sqrt(2)
                + self.validation_spacing * (1 + radius * self.curvature_limit) / 2)


class TrackMap:
    """Unknown/outside cells are blocked. Pixel rows increase with map-local y."""

    def __init__(self, free, resolution, origin=(0., 0., 0.), source_hash='synthetic',
                 occupied=None):
        values = np.asarray(free)
        if not np.isfinite(values).all() or not np.isin(values, [0, 1]).all():
            raise ValueError('free-space mask must be binary; unknown is not free')
        self.free = values.astype(bool)
        self.occupied = (~self.free if occupied is None else np.asarray(occupied, dtype=bool))
        if self.occupied.shape != self.free.shape or np.any(self.occupied & self.free):
            raise ValueError('observed occupied cells must be disjoint from free cells')
        if self.free.ndim != 2 or min(self.free.shape) < 3:
            raise ValueError('map must be a two-dimensional grid')
        if (not math.isfinite(resolution) or resolution <= 0
                or np.asarray(origin).shape != (3,) or not np.isfinite(origin).all()):
            raise ValueError('invalid map resolution or origin')
        self.resolution, self.origin = float(resolution), np.asarray(origin, dtype=float)
        a = self.origin[2]
        self.rotation = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        self.source_hash = source_hash
        padded = np.pad(self.free, 1, constant_values=False)
        self.distance = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * resolution

    @classmethod
    def load(cls, filename):
        path = Path(filename).expanduser().resolve()
        metadata = yaml.safe_load(path.read_text())
        if metadata.get('mode', 'trinary') != 'trinary':
            raise ValueError('only standard trinary occupancy maps are supported')
        image_path = path.parent / metadata['image']
        raw = np.asarray(Image.open(image_path).convert('L'))
        pixels = raw.astype(float) / 255
        probability = pixels if metadata.get('negate', 0) else 1 - pixels
        free_threshold, occupied_threshold = metadata['free_thresh'], metadata['occupied_thresh']
        if not 0 < free_threshold < occupied_threshold < 1:
            raise ValueError('invalid occupancy thresholds')
        digest = hashlib.sha256(path.read_bytes() + image_path.read_bytes()).hexdigest()
        # Nav2's trinary saver uses 205 for unknown; this recording's YAML free
        # threshold (.25) would otherwise reclassify that sentinel as free (.196).
        # Reserve it as blocked even if a threshold says otherwise: never invent space.
        return cls(np.flipud((probability < free_threshold) & (raw != 205)), metadata['resolution'],
                   metadata['origin'], digest,
                   occupied=np.flipud((probability > occupied_threshold) & (raw != 205)))

    def world(self, row_col):
        rc = np.asarray(row_col)
        return ((rc[..., ::-1] + .5) * self.resolution) @ self.rotation.T + self.origin[:2]

    def cells(self, xy):
        return ((np.asarray(xy) - self.origin[:2]) @ self.rotation) / self.resolution - .5

    def is_free(self, xy):
        cells = np.rint(self.cells(xy)).astype(int)
        inside = ((cells[..., 0] >= 0) & (cells[..., 0] < self.free.shape[1])
                  & (cells[..., 1] >= 0) & (cells[..., 1] < self.free.shape[0]))
        result = np.zeros(inside.shape, dtype=bool)
        c = cells[inside]
        result[inside] = self.free[c[:, 1], c[:, 0]]
        return result

    def clearance(self, xy):
        cells = self.cells(xy)
        shape = cells.shape[:-1]
        values = ndimage.map_coordinates(self.distance, cells.reshape(-1, 2)[:, ::-1].T,
                                         order=1, mode='constant', cval=0).reshape(shape)
        # Covers blocked cell extent and bilinear interpolation's possible overestimate.
        return np.maximum(0, values - math.sqrt(2) * self.resolution)

    def gradient(self, xy):
        h = self.resolution
        return np.stack([(self.clearance(xy + [h, 0]) - self.clearance(xy - [h, 0])) / (2*h),
                         (self.clearance(xy + [0, h]) - self.clearance(xy - [0, h])) / (2*h)],
                        axis=-1)


class PeriodicPath:
    """Geometric path only: no velocity or timing; interchangeable planner output."""

    def __init__(self, points, parameter=None):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 8:
            raise ValueError('closed path needs at least eight distinct 2D points')
        if not np.isfinite(points).all():
            raise ValueError('nonfinite path')
        edges = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
        if np.min(edges) < 1e-6:
            raise ValueError('duplicate/degenerate path points')
        self.points = points
        self.knots = (np.r_[0, np.cumsum(edges)] if parameter is None
                      else np.asarray(parameter, dtype=float))
        self.period = float(self.knots[-1])
        self.spline = CubicSpline(self.knots, np.vstack((points, points[0])), bc_type='periodic')

    def evaluate(self, t):
        p, d, dd = self.spline(t), self.spline(t, 1), self.spline(t, 2)
        speed = np.linalg.norm(d, axis=-1)
        if np.min(speed) < 1e-5:
            raise ValueError('spline has a cusp or vanishing tangent')
        curvature = (d[..., 0]*dd[..., 1] - d[..., 1]*dd[..., 0]) / speed**3
        return p, np.arctan2(d[..., 1], d[..., 0]), curvature, speed

    def objective(self):
        t = np.linspace(0, self.period, max(1000, len(self.points)*6), endpoint=False)
        _, _, k, speed = self.evaluate(t)
        return float(np.mean(k*k*speed) * self.period)


@dataclass
class TrackCorridor:
    """Ordered loop with signed lateral intervals in the reference normal frame."""

    reference: PeriodicPath
    normals: np.ndarray
    left_width: np.ndarray
    right_width: np.ndarray
    inner_boundary: np.ndarray
    outer_boundary: np.ndarray
    topology: dict


def extract_corridor(grid, config, clockwise=True, start=None):
    labels, count = ndimage.label(grid.free)
    sizes = np.bincount(labels.ravel())
    if count == 0:
        raise ValueError('map contains no free space')
    component = 1+np.argmax(sizes[1:])
    if start is not None:
        start = np.asarray(start, dtype=float)
        if start.shape != (2,) or not np.isfinite(start).all() or not grid.is_free(start[None])[0]:
            raise ValueError('planning start must lie in observed free space')
        x, y = np.rint(grid.cells(start)).astype(int)
        component = labels[y, x]
    selected = labels == component
    fraction = float(selected.sum() / grid.free.sum())
    if start is None and fraction < .98:
        raise ValueError('disconnected significant free-space components; review map')
    # With a known start, disconnected exterior observations are irrelevant to
    # this circuit. They are never joined, filled, or used to widen the track.
    # The selected component must still pass closed-loop topology and the final
    # dense body/steering checks. Unseeded extraction retains the ambiguity gate.
    if np.any(selected[[0, -1], :]) or np.any(selected[:, [0, -1]]):
        raise ValueError('free track touches map border; map may be incomplete')
    filled = ndimage.binary_fill_holes(selected)
    holes, number = ndimage.label(filled & ~selected)
    areas = np.bincount(holes.ravel()) * grid.resolution**2
    major = [i for i in range(1, number + 1) if areas[i] > .5]
    if len(major) != 1:
        raise ValueError('expected one significant infield; open or branched/multi-loop track')
    inner = holes == major[0]
    field = (ndimage.distance_transform_edt(filled)
             - ndimage.distance_transform_edt(~inner))
    contours = [p for p in find_contours(field, 0) if np.linalg.norm(p[0]-p[-1]) < 1e-6]
    if len(contours) != 1:
        raise ValueError('boundary bisector did not produce one closed loop')
    raw = grid.world(contours[0][:-1])
    area = .5*np.sum(raw[:, 0]*np.roll(raw[:, 1], -1)-raw[:, 1]*np.roll(raw[:, 0], -1))
    if (area > 0) == clockwise:
        raw = raw[::-1]
    # Remove raster stair-step noise, then resample by physical arc length.
    smooth, _ = splprep(np.vstack((raw, raw[0])).T, per=True,
                        s=len(raw)*config.smoothing**2)
    dense = np.asarray(splev(np.linspace(0, 1, max(2000, len(raw)*2)), smooth)).T
    cumulative = np.r_[0, np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))]
    n = max(32, int(math.ceil(cumulative[-1] / config.sample_spacing)))
    s = np.linspace(0, cumulative[-1], n, endpoint=False)
    points = np.column_stack([np.interp(s, cumulative, dense[:, i]) for i in range(2)])
    if start is not None:
        points = np.roll(points, -np.argmin(np.linalg.norm(points-start, axis=1)), axis=0)
    reference = PeriodicPath(points)
    p, heading, _, _ = reference.evaluate(reference.knots[:-1])
    normals = np.column_stack((-np.sin(heading), np.cos(heading)))
    widths = []
    max_ray = np.linalg.norm(grid.free.shape)*grid.resolution
    ray = np.arange(0, max_ray, grid.resolution/3)
    for sign in (1, -1):
        samples = p[:, None, :] + sign*normals[:, None, :]*ray[None, :, None]
        available = grid.is_free(samples)
        if not available[:, 0].all():
            raise ValueError('smoothed reference left free space; reduce smoothing/review map')
        first = np.argmax(~available, axis=1)
        widths.append(ray[np.maximum(first-1, 0)])
    boundaries = []
    for mask in (inner, filled):
        choices = find_contours(np.pad(mask, 1).astype(float), .5)
        contour = max(choices, key=len)-1
        boundaries.append(grid.world(contour))
    topology = {'free_component_fraction': fraction, 'infield_area_m2': float(areas[major[0]]),
                'component_selection': 'start_pose' if start is not None else 'largest',
                'discarded_free_area_m2': float((grid.free & ~selected).sum()*grid.resolution**2),
                'direction': 'clockwise' if clockwise else 'counterclockwise'}
    return TrackCorridor(reference, normals, widths[0], widths[1], *boundaries, topology)


def footprint_offsets(config, dense=False):
    if dense:
        x = np.linspace(-config.body_rear, config.body_front,
                        math.ceil((config.body_front+config.body_rear)/config.footprint_spacing)+1)
        y = np.linspace(-config.body_half_width, config.body_half_width,
                        math.ceil(2*config.body_half_width/config.footprint_spacing)+1)
    else:
        x = [-config.body_rear, 0, config.body_front]
        y = [-config.body_half_width, 0, config.body_half_width]
    xx, yy = np.meshgrid(x, y)
    return np.column_stack((xx.ravel(), yy.ravel()))


def footprint_world(points, heading, offsets):
    c, s = np.cos(heading)[:, None], np.sin(heading)[:, None]
    x = points[:, 0, None] + c*offsets[:, 0] - s*offsets[:, 1]
    y = points[:, 1, None] + s*offsets[:, 0] + c*offsets[:, 1]
    return np.stack((x, y), axis=-1)


def self_intersects(points):
    ends = np.roll(points, -1, axis=0)
    midpoints = (points+ends)/2
    radius = float(np.linalg.norm(ends-points, axis=1).max()) + 1e-9
    for i, j in cKDTree(midpoints).query_pairs(radius):
        if abs(i-j) in (1, len(points)-1):
            continue
        a, b, c, d = points[i], ends[i], points[j], ends[j]
        if (_cross(b-a, c-a)*_cross(b-a, d-a) <= 1e-15
                and _cross(d-c, a-c)*_cross(d-c, b-c) <= 1e-15
                and np.all(np.maximum(np.minimum(a, b), np.minimum(c, d))
                           <= np.minimum(np.maximum(a, b), np.maximum(c, d))+1e-9)):
            return True
    return False


def _cross(u, v):
    return u[0]*v[1]-u[1]*v[0]


def validate_path(grid, path, config, require_steering=True, debug_label=None):
    started = time.monotonic()
    if debug_label is not None:
        announce('path_validation', 'started', check=debug_label, require_steering=require_steering)
    # Parameter spacing is not arc length for an offset curve; oversample based on speed.
    probe = np.linspace(0, path.period, len(path.points)*5, endpoint=False)
    max_speed = float(path.evaluate(probe)[3].max())
    count = max(500, math.ceil(path.period*max_speed/config.validation_spacing))
    t = np.linspace(0, path.period, count, endpoint=False)
    points, heading, curvature, _ = path.evaluate(t)
    footprints = footprint_world(points, heading, footprint_offsets(config, dense=True))
    distances = grid.clearance(footprints)
    if debug_label is not None:
        announce('path_validation', 'footprint_checked', check=debug_label, samples=count,
                 elapsed_s=time.monotonic()-started, minimum_clearance_m=float(distances.min()))
    minimum = float(distances.min())
    # Feed the actually limiting dense body samples back into the next QP.
    offsets = footprint_offsets(config, dense=True)
    critical = []
    for i in np.argsort(distances.min(axis=1)):
        if any(min(abs(t[i]-a['parameter']), path.period-abs(t[i]-a['parameter'])) < .15
               for a in critical):
            continue
        j = int(np.argmin(distances[i]))
        critical.append({'parameter': float(t[i]), 'body_offset': offsets[j].tolist()})
        if len(critical) == 8:
            break
    crossing = self_intersects(points)
    peak = float(np.max(np.abs(curvature)))
    seam = max(float(np.linalg.norm(path.spline(0, k)-path.spline(path.period, k)))
               for k in (0, 1, 2))
    steering_ok = peak <= config.curvature_limit + 1e-5
    valid = (minimum >= config.clearance_required and not crossing and seam < 1e-7
             and (steering_ok or not require_steering))
    result = {'valid': bool(valid), 'minimum_footprint_clearance_m': minimum,
              'required_clearance_m': config.clearance_required, 'self_intersection': crossing,
              'peak_curvature_per_m': peak, 'curvature_limit_per_m': config.curvature_limit,
              'steering_valid': steering_ok, 'seam_error': seam, 'dense_samples': count}
    result['critical_footprints'] = critical
    if debug_label is not None:
        announce('path_validation', 'completed', check=debug_label,
                 elapsed_s=time.monotonic()-started, **validation_details(result))
    return result


def stored_planning_config(filename):
    """Restore the margins that accompany a route; older artifacts use defaults."""
    with np.load(filename, allow_pickle=False) as data:
        return (PlanningConfig(**json.loads(str(data['validation_config'])))
                if 'validation_config' in data else PlanningConfig())


def load_validated_path(filename, grid, config):
    """Future trackers must match the map and recheck against their current car geometry."""
    with np.load(filename, allow_pickle=False) as data:
        if (int(data['schema_version']) != 1 or str(data['frame']) != 'map'
                or str(data['map_sha256']) != grid.source_hash or not bool(data['validated'])):
            raise ValueError('path schema, frame, validation flag, or map fingerprint mismatch')
        path = PeriodicPath(data['control_points'], data['spline_knots'])
    if not validate_path(grid, path, config)['valid']:
        raise ValueError('stored path fails current geometry/clearance checks')
    return path
