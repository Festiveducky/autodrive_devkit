"""Robust point-to-line localization against a frozen occupancy map."""

import time
import math

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from skimage.measure import find_contours

from autodrive_roboracer.local_odometry import MatchResult, rotation, compose, inverse


class StaticMapMatcher:
    """Precompute map boundary geometry once; fit only a local SE(2) scan pose.

    Residual r_i = n_i dot (R(yaw)*p_i + t - q_i). Huber weighting suppresses
    isolated returns. The 3x3 normal matrix exposes unobservable parallel-wall
    motion; a rejected correction must never be used as a pose measurement.
    """

    def __init__(self, grid, maximum_correspondence=.5, maximum_residual=.05,
                 minimum_overlap=.6, maximum_iterations=15):
        targets, normals = [], []
        # Planning blocks both unknown and occupied. Localization must fit observed
        # walls only; free-to-unknown boundaries are not physical wall evidence.
        for contour in find_contours(grid.occupied.astype(float), .5):
            if len(contour) < 20:
                continue
            closed = np.linalg.norm(contour[0]-contour[-1]) < 1e-6
            points = grid.world(contour[:-1] if closed else contour)
            smooth = gaussian_filter1d(points, 1.5, axis=0, mode='wrap' if closed else 'nearest')
            tangent = np.roll(smooth, -1, axis=0)-np.roll(smooth, 1, axis=0)
            if not closed:
                tangent[0], tangent[-1] = smooth[1]-smooth[0], smooth[-1]-smooth[-2]
            length = np.linalg.norm(tangent, axis=1)
            good = length > 1e-6
            targets.append(smooth[good])
            normals.append(np.column_stack(
                (-tangent[good, 1], tangent[good, 0]))/length[good, None])
        if not targets:
            raise ValueError('map contains no usable wall boundary')
        self.targets, self.normals = np.vstack(targets), np.vstack(normals)
        self.tree = cKDTree(self.targets)
        self.maximum_correspondence = maximum_correspondence
        self.maximum_residual = maximum_residual
        self.minimum_overlap, self.maximum_iterations = minimum_overlap, maximum_iterations
        self.last_duration = None

    def match(self, points, initial):
        started = time.monotonic()
        points, pose = np.asarray(points, dtype=float), np.asarray(initial, dtype=float).copy()
        result = MatchResult()
        if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 35
                or pose.shape != (3,) or not np.isfinite(pose).all()
                or not np.isfinite(points).all()):
            result.reason = 'invalid or insufficient map-matching input'
            return result
        origin = pose.copy()
        for _ in range(self.maximum_iterations):
            rotated = points@rotation(pose[2]).T
            world = rotated+pose[:2]
            distance, index = self.tree.query(world)
            good = distance < self.maximum_correspondence
            if np.count_nonzero(good) < 35 or np.mean(good) < self.minimum_overlap:
                result.reason = 'insufficient map overlap'
                return result
            normal = self.normals[index[good]]
            residual = np.sum(normal*(world[good]-self.targets[index[good]]), axis=1)
            jacobian = np.column_stack((normal, -normal[:, 0]*rotated[good, 1]
                                        + normal[:, 1]*rotated[good, 0]))
            weight = np.minimum(1., .025/np.maximum(abs(residual), 1e-9))
            hessian = jacobian.T@(weight[:, None]*jacobian)
            eigen = np.linalg.eigvalsh(hessian)
            result.condition = float(eigen[-1]/max(eigen[0], 1e-12))
            if eigen[0] < 1e-6 or result.condition > 1e5:
                result.reason = 'unobservable map geometry'
                return result
            step = np.linalg.solve(hessian, -jacobian.T@(weight*residual))
            scale = max(1., np.linalg.norm(step[:2])/.15, abs(step[2])/.05)
            pose += step/scale
            if np.linalg.norm(pose[:2]-origin[:2]) > .5 or abs(pose[2]-origin[2]) > .25:
                result.reason = 'map correction exceeds local search gate'
                return result
            if np.linalg.norm(step) < 1e-5:
                break
        world = points@rotation(pose[2]).T+pose[:2]
        distance, index = self.tree.query(world)
        good = distance < self.maximum_correspondence
        residual = np.sum(self.normals[index[good]]*(world[good]-self.targets[index[good]]), axis=1)
        result.residual_m = float(np.sqrt(np.mean(residual**2)))
        result.overlap, result.correspondences = float(np.mean(good)), int(good.sum())
        result.motion = pose
        result.covariance = max(result.residual_m**2, .01**2)*np.linalg.inv(hessian)
        result.valid = (result.residual_m <= self.maximum_residual
                        and result.overlap >= self.minimum_overlap)
        result.reason = 'matched' if result.valid else 'map residual exceeds gate'
        self.last_duration = time.monotonic()-started
        return result


class MapLocalizer:
    """Odometry-predicted, map-corrected poses with bounded accepted innovations."""

    def __init__(self, matcher, initial_sensor_pose):
        self.matcher = matcher
        self.initial = np.asarray(initial_sensor_pose, dtype=float)
        self.previous_map = self.previous_odom = None
        self.candidate = self.candidate_points = None
        self.confirmations = 0
        self.innovation = None

    def update(self, points, odom_sensor_pose):
        local = np.asarray(odom_sensor_pose, dtype=float)
        predicted = (self.initial if self.previous_map is None else compose(
            self.previous_map, compose(inverse(self.previous_odom), local)))
        result = self.matcher.match(points, predicted)
        self.innovation = None
        if result.valid and self.previous_map is not None:
            innovation = result.motion-predicted
            innovation[2] = np.arctan2(np.sin(innovation[2]), np.cos(innovation[2]))
            self.innovation = innovation.tolist()
            if np.linalg.norm(innovation[:2]) > .15 or abs(innovation[2]) > .08:
                # A larger correction needs independent, mutually consistent fits;
                # one anomalous packet cannot move the control frame. The original
                # bounded local search remains mandatory; no global pose guessing.
                eligible = (np.linalg.norm(innovation[:2]) <= .4 and abs(innovation[2]) <= .15
                            and result.residual_m <= .8*self.matcher.maximum_residual
                            and result.overlap >= .8)
                correction = compose(result.motion, inverse(local))
                change = (None if self.candidate is None else
                          compose(inverse(self.candidate), correction))
                consistent = (change is not None and np.linalg.norm(change[:2]) < .035
                              and abs(math.atan2(math.sin(change[2]), math.cos(change[2]))) < .015)
                if eligible:
                    if not consistent:
                        self.confirmations = 0
                        self.candidate_points = None
                    if not np.array_equal(points, self.candidate_points):
                        self.confirmations += 1
                        self.candidate_points = np.array(points, copy=True)
                    self.candidate = correction
                else:
                    self.confirmations = 0
                    self.candidate = self.candidate_points = None
                if self.confirmations < 3:
                    result.valid, result.reason = False, 'map innovation exceeds tracking gate'
                else:
                    result.reason = 'map correction confirmed across independent scans'
        if result.valid:
            self.previous_map, self.previous_odom = result.motion.copy(), local.copy()
            self.confirmations = 0
            self.candidate = self.candidate_points = None
        elif result.reason != 'map innovation exceeds tracking gate':
            self.confirmations = 0
            self.candidate = self.candidate_points = None
        return result
