"""Robust point-to-line localization against a frozen occupancy map."""

import time
import math

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from skimage.measure import find_contours

from autodrive_roboracer.local_odometry import MatchResult, rotation, compose, inverse


def bounded_pose_proposal(hessian, gradient, change, radius=.5-1e-9, yaw_limit=.25):
    """Solve the 3D Gauss-Newton model inside translation-ball/yaw-box bounds.

    A scalar Lagrange multiplier enforces the ball; yaw is either free or fixed
    at its active bound. This preserves coupled yaw/lateral optimization that a
    Euclidean projection of the unconstrained solution would discard.
    """
    rhs = hessian@change-gradient

    def solution(multiplier):
        matrix = hessian+np.diag([multiplier, multiplier, 0.])
        value = np.linalg.solve(matrix, rhs)
        if abs(value[2]) > yaw_limit:
            value[2] = math.copysign(yaw_limit, value[2])
            value[:2] = np.linalg.solve(matrix[:2, :2], rhs[:2]-matrix[:2, 2]*value[2])
        return value

    value = solution(0.)
    if np.linalg.norm(value[:2]) <= radius:
        return value
    low, high = 0., max(1., float(np.diag(hessian).max()))
    while np.linalg.norm(solution(high)[:2]) > radius:
        high *= 2.
    for _ in range(32):
        middle = (low+high)/2
        if np.linalg.norm(solution(middle)[:2]) > radius:
            low = middle
        else:
            high = middle
    return solution(high)


class StaticMapMatcher:
    """Precompute map boundary geometry once; fit only a local SE(2) scan pose.

    Residual r_i = n_i dot (R(yaw)*p_i + t - q_i). Huber weighting suppresses
    isolated returns. The 3x3 normal matrix exposes unobservable parallel-wall
    motion; a rejected correction must never be used as a pose measurement.
    """

    def __init__(self, grid, maximum_correspondence=.5, maximum_residual=.05,
                 minimum_overlap=.6, maximum_iterations=15, minimum_normal_diversity=.02):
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
        if not 0 <= minimum_normal_diversity < .5:
            raise ValueError('normal diversity must be within zero and one half')
        self.minimum_normal_diversity = minimum_normal_diversity
        self.last_duration = None

    def recover_longitudinal(self, points, predicted, direction, radius):
        """Seed ICP with a bounded 1-D wall search, never a lateral/global search."""
        points = np.asarray(points, dtype=float)
        if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 35
                or not np.isfinite(points).all()):
            return None
        offsets = np.linspace(-radius, radius, int(np.ceil(2*radius/.05))+1)
        world = np.asarray(points)@rotation(predicted[2]).T+predicted[:2]
        queries = world[None, :, :]+offsets[:, None, None]*direction
        distance, _ = self.tree.query(queries.reshape(-1, 2))
        distance = distance.reshape(len(offsets), -1)
        # Saturation prevents a few absent/occluded walls from dominating the
        # search. Require agreement from nearly all returns after the ICP fit.
        costs = np.mean(np.minimum(distance, .10)**2, axis=1)
        best = int(np.argmin(costs))
        seed = np.array(predicted, copy=True)
        seed[:2] += offsets[best]*direction
        result = self.match(points, seed, allow_partial=True)
        change = result.motion-np.asarray(predicted)
        along = float(direction@change[:2])
        across = change[:2]-along*direction
        yaw = math.atan2(math.sin(change[2]), math.cos(change[2]))
        if (not result.valid or result.partial_geometry or result.at_search_bound
                or result.overlap < .95 or result.residual_m > .025
                or abs(along) > radius or np.linalg.norm(across) > .15 or abs(yaw) > .08):
            return None
        return result

    def match(self, points, initial, allow_partial=False, minimum_normal_diversity=None):
        started = time.monotonic()
        points, pose = np.asarray(points, dtype=float), np.asarray(initial, dtype=float).copy()
        result = MatchResult()
        diversity_threshold = (self.minimum_normal_diversity if minimum_normal_diversity is None
                               else float(minimum_normal_diversity))
        if not 0 <= diversity_threshold < .5:
            raise ValueError('normal diversity must be within zero and one half')
        if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 35
                or pose.shape != (3,) or not np.isfinite(pose).all()
                or not np.isfinite(points).all()):
            result.reason = 'invalid or insufficient map-matching input'
            return result
        origin = pose.copy()
        polishing = False
        for iteration in range(2*self.maximum_iterations):
            polishing |= iteration >= self.maximum_iterations
            rotated = points@rotation(pose[2]).T
            world = rotated+pose[:2]
            distance, index = self.tree.query(world)
            good = distance < self.maximum_correspondence
            all_residual = np.sum(self.normals[index]*(world-self.targets[index]), axis=1)
            result.raw_residual_m = (float(np.sqrt(np.mean(all_residual[good]**2)))
                                     if good.any() else 0.)
            if polishing:
                # The first Huber fit can approach from an offset prior. Once
                # aligned, remove gross normal-distance outliers and refit so
                # they cannot fabricate observability or veto a good majority.
                good &= abs(all_residual) <= 2*self.maximum_residual
            result.motion = pose.copy()  # Diagnostic only unless valid becomes true.
            result.overlap, result.correspondences = float(np.mean(good)), int(good.sum())
            result.residual_m = (float(np.sqrt(np.mean(all_residual[good]**2)))
                                 if good.any() else 0.)
            if np.count_nonzero(good) < 35 or np.mean(good) < self.minimum_overlap:
                result.reason = 'insufficient map overlap'
                return result
            normal = self.normals[index[good]]
            residual = np.sum(normal*(world[good]-self.targets[index[good]]), axis=1)
            jacobian = np.column_stack((normal, -normal[:, 0]*rotated[good, 1]
                                        + normal[:, 1]*rotated[good, 0]))
            weight = np.minimum(1., .025/np.maximum(abs(residual), 1e-9))
            hessian = jacobian.T@(weight[:, None]*jacobian)
            eigen, basis = np.linalg.eigh(hessian)
            result.condition = float(eigen[-1]/max(eigen[0], 1e-12))
            normal_eigen, normal_basis = np.linalg.eigh(normal.T@(weight[:, None]*normal))
            result.normal_diversity = float(normal_eigen[0]/max(normal_eigen.sum(), 1e-12))
            if result.normal_diversity < diversity_threshold:
                # Raster stair steps can make parallel walls algebraically full
                # rank. Normal-direction diversity detects their weak physical
                # translation mode independently of yaw's distance/units scale.
                modes = np.column_stack((np.r_[normal_basis[:, 1], 0.], [0., 0., 1.]))
            elif eigen[0] < 1e-6 or result.condition > 1e5:
                observed = eigen > max(1e-6, eigen[-1]/1e5)
                modes = basis[:, observed]
            else:
                modes = np.eye(3)
            result.partial_geometry = modes.shape[1] < 3
            reduced = modes.T@hessian@modes
            if ((result.partial_geometry and not allow_partial) or modes.shape[1] < 2
                    or np.linalg.eigvalsh(reduced)[0] < 1e-6):
                result.reason = 'unobservable map geometry'
                return result
            if result.partial_geometry:
                step = -modes@np.linalg.solve(reduced, modes.T@jacobian.T@(weight*residual))
                # Removing bad correspondences can reveal a previously hidden
                # null mode. Undo any drift they induced away from the seed.
                change = pose-origin
                step -= change-modes@(modes.T@change)
            else:
                proposal = origin+bounded_pose_proposal(
                    hessian, jacobian.T@(weight*residual), pose-origin)
                step = proposal-pose
            scale = max(1., np.linalg.norm(step[:2])/.15, abs(step[2])/.05)
            proposal = pose+step/scale
            change = proposal-origin
            distance = np.linalg.norm(change[:2])
            if distance > .5:
                proposal[:2] = origin[:2]+change[:2]*((.5-1e-9)/distance)
            proposal[2] = np.clip(proposal[2], origin[2]-.25, origin[2]+.25)
            # Optimize WITHIN the local trust region. A boundary proposal still
            # needs real residual/overlap validation; it is not a global search.
            applied = proposal-pose
            pose = proposal
            if np.linalg.norm(applied) < 1e-5:
                if polishing:
                    break
                polishing = True
        world = points@rotation(pose[2]).T+pose[:2]
        distance, index = self.tree.query(world)
        good = distance < self.maximum_correspondence
        residual = np.sum(self.normals[index]*(world-self.targets[index]), axis=1)
        result.raw_residual_m = float(np.sqrt(np.mean(residual[good]**2))) if good.any() else 0.
        good &= abs(residual) <= 2*self.maximum_residual
        if good.sum() < 35 or np.mean(good) < self.minimum_overlap:
            result.reason = 'insufficient map inlier overlap'
            return result
        residual = residual[good]
        result.residual_m = float(np.sqrt(np.mean(residual**2)))
        result.overlap, result.correspondences = float(np.mean(good)), int(good.sum())
        result.motion = pose
        result.at_search_bound = bool(np.linalg.norm(pose[:2]-origin[:2]) >= .5-1e-6
                                      or abs(pose[2]-origin[2]) >= .25-1e-6)
        variance = max(result.residual_m**2, .01**2)
        result.covariance = variance*modes@np.linalg.inv(reduced)@modes.T
        if result.partial_geometry:
            result.covariance += .05**2*(np.eye(3)-modes@modes.T)
        result.valid = (result.residual_m <= self.maximum_residual
                        and result.overlap >= self.minimum_overlap)
        result.reason = ('matched partial geometry' if result.partial_geometry else 'matched') \
            if result.valid else 'map residual exceeds gate'
        if result.valid and result.at_search_bound:
            result.reason = 'matched at local search bound'
        self.last_duration = time.monotonic()-started
        return result


class MapLocalizer:
    """Odometry-predicted, map-corrected poses with bounded accepted innovations."""

    def __init__(self, matcher, initial_sensor_pose, allow_partial=False,
                 translation_innovation_gate=.15, accept_valid_local_fits=False):
        self.matcher = matcher
        self.initial = np.asarray(initial_sensor_pose, dtype=float)
        self.previous_map = self.previous_odom = None
        self.candidate = self.candidate_points = None
        self.confirmations = 0
        self.innovation = None
        self.allow_partial = allow_partial
        if not math.isfinite(translation_innovation_gate) or translation_innovation_gate <= 0:
            raise ValueError('translation innovation gate must be positive and finite')
        self.translation_innovation_gate = translation_innovation_gate
        self.accept_valid_local_fits = accept_valid_local_fits
        self.partial_distance = 0.
        self.weak_direction = None
        self.recovery_attempted = self.recovery_selected = False
        self.predicted_pose = None
        self.normal_diversity_threshold = matcher.minimum_normal_diversity

    @property
    def longitudinal_radius(self):
        """Three-sigma envelope for an uncalibrated 3% distance-scale prior."""
        return min(1.5, .15+3*.03*self.partial_distance)

    def update(self, points, odom_sensor_pose):
        local = np.asarray(odom_sensor_pose, dtype=float)
        predicted = (self.initial if self.previous_map is None else compose(
            self.previous_map, compose(inverse(self.previous_odom), local)))
        self.predicted_pose = np.array(predicted, copy=True)
        self.recovery_attempted = self.recovery_selected = False
        threshold = self.matcher.minimum_normal_diversity
        if self.allow_partial and self.weak_direction is not None:
            # Parallel raster walls can hover just above the entry threshold.
            # Clearing the weak-axis state on each such fit accumulates many
            # individually small, false longitudinal corrections. Require more
            # independent wall directions to release an established weak mode.
            threshold = max(threshold, min(.05, 2.5*threshold))
        self.normal_diversity_threshold = threshold
        result = self.matcher.match(points, predicted, allow_partial=self.allow_partial)
        if (self.allow_partial and self.weak_direction is not None and result.valid
                and not result.partial_geometry and result.normal_diversity < threshold):
            # Inspect the converged full fit first: approaching a real end wall
            # from an offset prior may initially have poor correspondences, but
            # finish with strong geometry. Only a still-ambiguous final fit is
            # repeated with its weak translation held to the motion prior.
            result = self.matcher.match(points, predicted, allow_partial=True,
                                        minimum_normal_diversity=threshold)
        recovered = False
        if (self.weak_direction is not None and self.partial_distance > 1.
                and self.longitudinal_radius > .5
                and (not result.valid or result.at_search_bound)):
            self.recovery_attempted = True
            recovery = self.matcher.recover_longitudinal(
                points, predicted, self.weak_direction, self.longitudinal_radius)
            if recovery is not None:
                result, recovered = recovery, True
                self.recovery_selected = True
        self.innovation = None
        if result.valid and self.previous_map is not None:
            innovation = result.motion-predicted
            innovation[2] = np.arctan2(np.sin(innovation[2]), np.cos(innovation[2]))
            self.innovation = innovation.tolist()
            if (not self.accept_valid_local_fits
                    and (np.linalg.norm(innovation[:2]) > self.translation_innovation_gate
                         or abs(innovation[2]) > .08)):
                # A larger correction needs independent, mutually consistent fits;
                # one anomalous packet cannot move the control frame. The original
                # bounded local search remains mandatory; no global pose guessing.
                weak_recovery = False
                if self.weak_direction is not None and self.partial_distance > 0:
                    along = float(self.weak_direction@innovation[:2])
                    across = innovation[:2]-along*self.weak_direction
                    # Distinct geometry can recover accumulated corridor travel
                    # error inside the independently bounded weak-axis envelope.
                    # This does not grant a larger lateral or yaw correction.
                    radius = self.longitudinal_radius if recovered else .5
                    weak_recovery = (not result.partial_geometry
                                     and abs(along) <= radius
                                     and np.linalg.norm(across) <= .15
                                     and abs(innovation[2]) <= .08)
                fit_quality = (result.residual_m <= .8*self.matcher.maximum_residual
                               and result.overlap >= .8)
                # A constrained step can retain a small unresolved distance
                # bias. Use the configured residual gate with stricter overlap
                # and geometric diversity, still requiring three distinct fits.
                bounded_quality = (weak_recovery and result.at_search_bound
                                   and result.residual_m <= self.matcher.maximum_residual
                                   and result.overlap >= .95 and result.normal_diversity >= .1)
                eligible = ((np.linalg.norm(innovation[:2]) <= .4 or weak_recovery)
                            and abs(innovation[2]) <= .15 and (fit_quality or bounded_quality))
                correction = compose(result.motion, inverse(local))
                change = (None if self.candidate is None else
                          compose(inverse(compose(self.candidate, local)), result.motion))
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
            if result.partial_geometry:
                if self.previous_odom is not None:
                    self.partial_distance += float(np.linalg.norm(local[:2]-self.previous_odom[:2]))
                # A provisional 3% distance uncertainty grows in the unobserved
                # mode; repeated wall fits must not claim absolute forward fixes.
                _, vectors = np.linalg.eigh(result.covariance)
                weak = vectors[:, -1]
                translation = weak[:2]
                if np.linalg.norm(translation) > .9:
                    self.weak_direction = translation/np.linalg.norm(translation)
                result.covariance += np.outer(weak, weak)*(.03*self.partial_distance)**2
            else:
                self.partial_distance = 0.
                self.weak_direction = None
            self.previous_map, self.previous_odom = result.motion.copy(), local.copy()
            self.confirmations = 0
            self.candidate = self.candidate_points = None
        elif result.reason != 'map innovation exceeds tracking gate':
            self.confirmations = 0
            self.candidate = self.candidate_points = None
        return result
