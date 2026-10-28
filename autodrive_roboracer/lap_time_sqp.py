"""Sequential QPs jointly linearizing line geometry and squared speed.

All corner locations and acceleration regions come from the input corridor. Each
accepted step must improve the real periodic speed-envelope time and pass dense
footprint, steering-angle and steering-rate validation.
"""

from dataclasses import asdict, replace
import json
import math

import numpy as np
import osqp
from scipy import sparse

from autodrive_roboracer.minimum_curvature import linearization, path_from_offsets
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world, validate_path
from autodrive_roboracer.track_planning import arc_samples
from autodrive_roboracer.steering_smoothing import smooth_steering_seed, optimize_parameterization


def timed_path(path, limits, spacing=.04):
    s, points, heading, curvature, length = arc_samples(path, spacing)
    velocity = speed_profile(s, curvature, length, limits)
    ds = np.diff(np.r_[s, length])
    seconds = float(np.sum(2*ds/(velocity+np.roll(velocity, -1))))
    return seconds, (s, points, heading, curvature, velocity, length)


def optimize_time_line(grid, corridor, config, limits, initial_offsets,
                       steering_limit=.35, steering_rate=1., max_iterations=60,
                       steering_rate_fraction=.5, straight_sprint=False):
    if (not all(math.isfinite(v) and v > 0 for v in (steering_limit, steering_rate))
            or max_iterations < 1):
        raise ValueError('invalid timing planner settings')
    if not math.isfinite(steering_rate_fraction) or not 0 < steering_rate_fraction <= 1:
        raise ValueError('steering rate fraction must be within zero and one')
    ref = corridor.reference
    n = len(ref.points)
    alpha0 = np.asarray(initial_offsets, dtype=float)
    lateral = config.body_half_width+config.clearance_required
    lower, upper = -corridor.right_width+lateral, corridor.left_width-lateral
    if (alpha0.shape != (n,) or corridor.normals.shape != (n, 2)
            or lower.shape != (n,) or upper.shape != (n,)
            or not np.isfinite(np.r_[alpha0, lower, upper, corridor.normals.ravel()]).all()
            or not np.allclose(np.linalg.norm(corridor.normals, axis=1), 1., atol=1e-5)):
        raise ValueError('invalid corridor offsets, widths or unit normals')
    if np.any(alpha0 < lower-1e-6) or np.any(alpha0 > upper+1e-6):
        raise ValueError('initial path lies outside corridor offset bounds')
    limit = min(config.curvature_limit, math.tan(steering_limit)/config.wheelbase)

    def assess(alpha):
        if np.any(alpha < lower-1e-6) or np.any(alpha > upper+1e-6):
            return None, dict(valid=False, reason='offset bounds'), math.inf, False
        path = path_from_offsets(corridor, alpha)
        validation = validate_path(grid, path, config)
        if not validation['valid']:
            return path, validation, math.inf, False
        seconds, samples = timed_path(path, limits)
        s, _, _, curvature, velocity, _ = samples
        delta = np.arctan(config.wheelbase*curvature)
        rate = velocity*abs(np.roll(delta, -1)-np.roll(delta, 1))/(2*(s[1]-s[0]))
        admissible = (validation['valid'] and max(abs(curvature)) <= limit+1e-6
                      and max(rate) <= steering_rate+1e-6)
        validation.update(planned_steering_rate_rad_s=float(max(rate)),
                          tracking_angle_valid=bool(max(abs(curvature)) <= limit+1e-6))
        return path, validation, seconds, admissible

    initial, initial_validation, baseline, admissible = assess(alpha0)
    if not admissible:
        raise ValueError('baseline violates footprint or tracking angle/rate limits')
    hardware_rate = steering_rate
    baseline_rate = initial_validation['planned_steering_rate_rad_s']
    # Preserve baseline feasibility while reserving actuator authority for error
    # correction. This uses the given route and vehicle, never a named corner.
    steering_rate = min(hardware_rate, max(baseline_rate, steering_rate_fraction*hardware_rate))
    # A reserved rate must constrain the velocity envelope itself. Comparing a
    # hardware-rate envelope against a smaller rate rejects every rate-limited
    # candidate regardless of how much its steering geometry improves.
    limits = replace(limits, steering_rate=min(
        steering_rate, limits.steering_rate or hardware_rate))
    initial, initial_validation, baseline, admissible = assess(alpha0)
    if not admissible:
        raise ValueError('baseline violates consistent planning rate envelope')
    best_path, best_alpha = initial, alpha0.copy()
    best_time, best_validation = baseline, initial_validation
    straight_weight = .03 if straight_sprint else 0.

    def merit(curve, seconds):
        if not straight_weight:
            return seconds
        distance, _, _, bend, total = arc_samples(curve, .08)
        # A subquadratic turning cost encourages near-zero curvature over long
        # runs, allowing turning to concentrate into smooth, constrained bends.
        return seconds + straight_weight*float(np.sum(
            np.diff(np.r_[distance, total])*np.log1p((bend/.1)**2)))
    history = []
    t = np.linspace(0., ref.period, max(128, 2*n), endpoint=False)
    m = len(t)
    physical_grip = limits.friction*9.81*limits.grip_fraction
    lateral_budget = min(limits.lateral_acceleration, physical_grip)
    cycle = sparse.coo_matrix((np.r_[-np.ones(m), np.ones(m)],
                               (np.r_[np.arange(m), np.arange(m)],
                                np.r_[np.arange(m), (np.arange(m)+1) % m])), shape=(m, m)).tocsc()
    # A corridor-relative interior start permits a different local basin without
    # prescribing a corner shape. It is never deployed unless it beats the source.
    smoothing_config = replace(config, max_steering_angle=min(
        config.max_steering_angle, steering_limit))
    smoothed, smoothing_history = smooth_steering_seed(
        grid, corridor, smoothing_config, limits, alpha0,
        iterations=min(12, max_iterations))
    smoothed, peak_history = smooth_steering_seed(
        grid, corridor, smoothing_config, limits, smoothed,
        iterations=min(12, max_iterations), power=4.)
    smoothing_history += peak_history
    starts = [smoothed]
    if np.max(abs(alpha0)) > 1e-8:
        starts.append(alpha0*.5)
    for seed, start in enumerate(starts):
        path, validation, objective, good = assess(start)
        if not validation['valid'] or not validation.get('tracking_angle_valid'):
            continue
        if good and objective < best_time:
            best_path, best_alpha = path, start.copy()
            best_time, best_validation = objective, validation
        alpha = start.copy()
        time_polish = False
        for iteration in range(max_iterations):
            # Explore straighter local basins first, then spend the remaining
            # iterations purely on speed. A straightness preference must not
            # prevent taking a faster exit once that basin has been reached.
            straight_weight = (.03 if straight_sprint and not time_polish
                               and iteration < max(1, max_iterations//2) else 0.)
            k, j, _, b, jyaw = linearization(corridor, alpha, t)
            points, heading, _, _ = path.evaluate(t)
            difference = np.roll(points, -1, axis=0)-points
            ds = np.linalg.norm(difference, axis=1)
            db = np.roll(b, -1, axis=0)-b
            jds = (difference[:, 0, None]*db*corridor.normals[:, 0]
                   + difference[:, 1, None]*db*corridor.normals[:, 1])/ds[:, None]
            s = np.r_[0., np.cumsum(ds[:-1])]
            v = speed_profile(s, k, float(ds.sum()), limits)
            w, following = v*v, np.roll(v, -1)
            previous, ds_previous = np.roll(v, 1), np.roll(ds, 1)
            g_speed = -(ds/(v*(v+following)**2)+ds_previous/(v*(previous+v)**2))
            h_speed = (ds/(2*v**3*(v+following)**2)+ds/(v*v*(v+following)**3)
                       + ds_previous/(2*v**3*(previous+v)**2)
                       + ds_previous/(v*v*(previous+v)**3))
            cross = ds/(v*following*(v+following)**3)
            h_w = sparse.diags(h_speed+1e-7, format='csc')
            row = np.r_[np.arange(m), (np.arange(m)+1) % m]
            col = np.r_[(np.arange(m)+1) % m, np.arange(m)]
            h_w += sparse.coo_matrix((np.r_[cross, cross], (row, col)), shape=(m, m)).tocsc()
            # Relative squared-speed steps avoid mixing metre-scale offsets
            # with large v^2 values in the QP's primal and dual residuals.
            speed_scale = sparse.diags(w, format='csc')
            h = sparse.block_diag((sparse.eye(n)*1e-3, speed_scale@h_w@speed_scale),
                                  format='csc')
            g = np.r_[jds.T@(2/(v+following)), w*g_speed]
            if straight_weight:
                weights = straight_weight*ds/(.1**2+k*k)
                h += sparse.block_diag((sparse.csc_matrix(2*j.T@(weights[:, None]*j)),
                                        sparse.csc_matrix((m, m))), format='csc')
                g[:n] += 2*j.T@(weights*k)

            offsets = footprint_offsets(config)
            critical = validation['critical_footprints']
            tc = np.r_[t, [item['parameter'] for item in critical]]
            if critical:
                offsets = np.unique(np.vstack((offsets, [c['body_offset'] for c in critical])),
                                    axis=0)
            _, _, _, bc, jac_yaw = linearization(corridor, alpha, tc)
            pc, hc, _, _ = path.evaluate(tc)
            body = footprint_world(pc, hc, offsets)
            clearance, gradient = grid.clearance(body), grid.gradient(body)
            co, si = np.cos(hc)[:, None], np.sin(hc)[:, None]
            dx, dy = -si*offsets[:, 0]-co*offsets[:, 1], co*offsets[:, 0]-si*offsets[:, 1]
            jc = ((gradient[:, :, 0, None]*corridor.normals[:, 0]
                   + gradient[:, :, 1, None]*corridor.normals[:, 1])*bc[:, None, :]
                  + (gradient[:, :, 0]*dx+gradient[:, :, 1]*dy)[:, :, None]
                  * jac_yaw[:, None, :]).reshape(-1, n)

            delta = np.arctan(config.wheelbase*k)
            jd = config.wheelbase*j/(1+(config.wheelbase*k[:, None])**2)
            delta_difference = np.roll(delta, -1)-delta
            faster = np.where(v >= following, np.arange(m), (np.arange(m)+1) % m)
            vf = np.maximum(v, following)
            rate = vf*delta_difference/ds
            jr = vf[:, None]*(
                (np.roll(jd, -1, axis=0)-jd)/ds[:, None]
                - delta_difference[:, None]*jds/ds[:, None]**2)
            jrw = sparse.coo_matrix(
                (delta_difference/(2*vf*ds), (np.arange(m), faster)), shape=(m, m)).tocsc()
            force = np.maximum(w, np.roll(w, -1))*np.maximum(abs(k), np.roll(abs(k), -1))
            available = np.sqrt(np.maximum(0., physical_grip**2-force**2))
            acceleration, braking = np.minimum(limits.acceleration, available), np.minimum(
                limits.deceleration, available)

            def block(a, speed=None):
                a = np.array(a, copy=True)
                a[abs(a) < 1e-9] = 0.
                return sparse.hstack((sparse.csc_matrix(a),
                                      sparse.csc_matrix((len(a), m)) if speed is None
                                      else speed@speed_scale),
                                     format='csc')

            matrix = sparse.vstack(
                (sparse.eye(n+m), block(j), block(w[:, None]*j, sparse.diags(k)),
                 block(jr, jrw), block(-2*acceleration[:, None]*jds, cycle),
                 block(-2*braking[:, None]*jds, -cycle), block(jc)), format='csc')
            energy_change = np.roll(w, -1)-w
            lo = np.r_[np.maximum(lower-alpha, -config.trust_region),
                       np.maximum(.01/w-1., -.25), -limit-k, -lateral_budget-w*k,
                       -steering_rate-rate, np.full(2*m, -np.inf),
                       config.clearance_required-clearance.ravel()]
            hi = np.r_[np.minimum(upper-alpha, config.trust_region),
                       np.minimum(limits.maximum**2/w-1., .25), limit-k, lateral_budget-w*k,
                       steering_rate-rate, 2*acceleration*ds-energy_change,
                       2*braking*ds+energy_change, np.full(clearance.size, np.inf)]
            solver = osqp.OSQP()
            try:
                solver.setup(P=h, q=g, A=matrix, l=lo, u=hi, eps_abs=1e-4, eps_rel=1e-4,
                             max_iter=3000, verbose=False, polishing=True,
                             adaptive_rho_interval=50)
                result = solver.solve(raise_error=False)
            except Exception as exc:
                history.append(dict(seed=seed, iteration=iteration, exception=str(exc)))
                break
            # An inexact QP can still supply a useful search direction. Only the
            # independently re-evaluated, feasible descent step may be retained.
            if (result.info.status_val not in (1, 2, 7) or result.x is None
                    or not np.isfinite(result.x).all()):
                history.append(dict(seed=seed, iteration=iteration, status=result.info.status))
                break
            accepted = False
            old_violation = max(0., validation['planned_steering_rate_rad_s']-steering_rate)
            for scale in (1., .5, .25, .125, .0625, .03125, .015625, .0078125):
                candidate_alpha = alpha+scale*result.x[:n]
                candidate, valid, seconds, good = assess(candidate_alpha)
                if not valid['valid'] or not valid.get('tracking_angle_valid'):
                    continue
                violation = max(0., valid['planned_steering_rate_rad_s']-steering_rate)
                restoring = old_violation > 1e-6
                if restoring:
                    # Private seed restoration may temporarily sacrifice time;
                    # it is never exported until every tracking constraint passes.
                    gain = old_violation-violation
                    if gain <= 1e-6:
                        continue
                else:
                    gain = merit(path, objective)-merit(candidate, seconds)
                    if not good or gain <= 1e-6:
                        continue
                alpha, path, validation, objective = candidate_alpha, candidate, valid, seconds
                event = dict(seed=seed, iteration=iteration, estimated_lap_s=seconds,
                             phase='rate_restoration' if restoring else 'time_descent',
                             straightness_weight=straight_weight,
                             step_scale=scale, qp_iterations=result.info.iter,
                             qp_status=result.info.status,
                             qp_seconds=result.info.run_time,
                             minimum_clearance_m=valid['minimum_footprint_clearance_m'])
                history.append(event)
                print(json.dumps(event), flush=True)
                if good and objective < best_time:
                    best_path, best_alpha = path, alpha.copy()
                    best_time, best_validation = objective, validation
                accepted = True
                break
            if (not accepted or gain < 1e-5) and straight_weight:
                time_polish = True
                continue
            if not accepted or gain < 1e-5:
                break
    candidate, candidate_alpha, parameterized_corridor, knot_history = optimize_parameterization(
        grid, corridor, smoothing_config, limits, best_alpha,
        smoothing_iterations=min(8, max_iterations))
    candidate_time, samples = timed_path(candidate, limits)
    s, _, _, k, velocity, _ = samples
    delta = np.arctan(config.wheelbase*k)
    rate = velocity*abs(np.roll(delta, -1)-np.roll(delta, 1))/(2*(s[1]-s[0]))
    check = validate_path(grid, candidate, config)
    check.update(planned_steering_rate_rad_s=float(max(rate)),
                 tracking_angle_valid=bool(max(abs(k)) <= limit+1e-6))
    if (check['valid'] and check['tracking_angle_valid'] and max(rate) <= hardware_rate+1e-6
            and candidate_time < best_time):
        best_path, best_alpha, best_time, best_validation = (
            candidate, candidate_alpha, candidate_time, check)
        reference_knots = parameterized_corridor.reference.knots
    else:
        reference_knots = corridor.reference.knots
    improved = best_time < baseline-1e-4
    return best_path, best_alpha, dict(
        planner='straight_line_sprint_sqp' if straight_sprint else 'lap_time_lifted_sqp',
        optimized=improved, fallback_used=not improved,
        baseline_estimated_lap_s=baseline, estimated_lap_s=best_time,
        improvement_fraction=1-best_time/baseline, velocity_limits=asdict(limits),
        hardware_steering_rate_rad_s=hardware_rate,
        baseline_planned_steering_rate_rad_s=baseline_rate,
        planning_steering_rate_budget_rad_s=steering_rate,
        steering_smoothing_iterations=smoothing_history,
        reference_knots=reference_knots.tolist(), parameterization_iterations=knot_history,
        validation=best_validation, iterations=history,
        limitation='local model-based optimum; no global or simulator lap-time guarantee')
