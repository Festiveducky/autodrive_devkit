"""Sequential QPs jointly linearizing line geometry and squared speed.

All corner locations and acceleration regions come from the input corridor. Each
accepted step must improve the real periodic speed-envelope time and pass dense
footprint, steering-angle and steering-rate validation.
"""

from dataclasses import asdict, replace
import math
import time

import numpy as np
import osqp
from scipy import sparse

from autodrive_roboracer.minimum_curvature import linearization, path_from_offsets
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world, validate_path
from autodrive_roboracer.track_planning import arc_samples
from autodrive_roboracer.steering_smoothing import smooth_steering_seed, optimize_parameterization
from autodrive_roboracer.steering_smoothing import rejected_footprints
from autodrive_roboracer.planning_budget import expired, solver_budget
from autodrive_roboracer.planning_diagnostics import announce, validation_details, qp_completed


def timed_path(path, limits, spacing=.04):
    s, points, heading, curvature, length = arc_samples(path, spacing)
    velocity = speed_profile(s, curvature, length, limits)
    ds = np.diff(np.r_[s, length])
    seconds = float(np.sum(2*ds/(velocity+np.roll(velocity, -1))))
    return seconds, (s, points, heading, curvature, velocity, length)


def controller_seed_scorer(filename, strategy):
    """Score safe geometric seeds with the same envelope used during racing."""
    from pathlib import Path
    import yaml
    from autodrive_roboracer.racing_reference import SpeedLimits
    limits = None

    def score(path):
        nonlocal limits
        if limits is None:
            p = yaml.safe_load(Path(filename).read_text())['nmpc_tracker']['ros__parameters']
            limits = SpeedLimits(maximum=p['maximum_speed'], friction=p['friction'],
                                 grip_fraction=p['grip_fraction'],
                                 lateral_acceleration=p['lateral_acceleration'],
                                 acceleration=p['acceleration'], deceleration=p['coast_deceleration'],
                                 steering_rate=p['steering_rate'], wheelbase=p['lf']+p['lr'],
                                 steering_rate_fraction=p.get('planning_steering_rate_fraction', 1.),
                                 maximum_turn_speed=p.get('maximum_turn_speed'),
                                 strategy=strategy)
        return timed_path(path, limits)[0]
    return score


def optimize_time_line(grid, corridor, config, limits, initial_offsets,
                       steering_limit=.35, steering_rate=1., max_iterations=60,
                       steering_rate_fraction=.5, straight_sprint=False, max_seconds=None,
                       progress=None):
    started = time.monotonic()
    if max_seconds is not None and (not math.isfinite(max_seconds) or max_seconds <= 0):
        raise ValueError('planning budget must be positive and finite')
    deadline = None if max_seconds is None else started+max_seconds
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

    def assess(alpha, label=None):
        if np.any(alpha < lower-1e-6) or np.any(alpha > upper+1e-6):
            return None, dict(valid=False, reason='offset bounds'), math.inf, False
        path = path_from_offsets(corridor, alpha)
        validation = validate_path(grid, path, config, debug_label=label)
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

    initial, initial_validation, baseline, admissible = assess(alpha0, 'lap-time baseline')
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
    if progress is not None:
        progress.update(best_path, best_time, best_validation, 'steering smoothing')

    def retain_smoothed(value):
        nonlocal best_path, best_alpha, best_time, best_validation
        candidate, check, seconds, good = assess(value)
        if good and seconds < best_time:
            best_path, best_alpha, best_time, best_validation = candidate, value.copy(), seconds, check
            if progress is not None:
                progress.update(best_path, best_time, best_validation, 'steering smoothing')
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
        iterations=min(12, max_iterations), deadline=deadline, on_candidate=retain_smoothed)
    smoothed, peak_history = smooth_steering_seed(
        grid, corridor, smoothing_config, limits, smoothed,
        iterations=min(12, max_iterations), power=4., deadline=deadline, on_candidate=retain_smoothed)
    smoothing_history += peak_history
    starts = [smoothed]
    if np.max(abs(alpha0)) > 1e-8:
        starts.append(alpha0*.5)
    for seed, start in enumerate(starts):
        if seed > 0 and expired(deadline):
            break
        path, validation, objective, good = assess(start)
        if not validation['valid'] or not validation.get('tracking_angle_valid'):
            announce('lap_time_seed', 'rejected', seed=seed, **validation_details(validation))
            continue
        if good and objective < best_time:
            best_path, best_alpha = path, start.copy()
            best_time, best_validation = objective, validation
        alpha = start.copy()
        time_polish = False
        trust_region, retries = config.trust_region, 0
        extra_critical = []
        stop_reason = 'iteration limit'
        announce('lap_time_seed', 'started', seed=seed, estimated_lap_s=objective,
                 max_iterations=max_iterations)
        for iteration in range(max_iterations):
            if progress is not None:
                progress.set_stage(f'line search, seed {seed+1}, iteration {iteration+1}')
            if expired(deadline):
                stop_reason = 'time budget'
                break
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
            critical = validation['critical_footprints']+extra_critical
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
            lo = np.r_[np.maximum(lower-alpha, -trust_region),
                       np.maximum(.01/w-1., -.25), -limit-k, -lateral_budget-w*k,
                       -steering_rate-rate, np.full(2*m, -np.inf),
                       config.clearance_required-clearance.ravel()]
            hi = np.r_[np.minimum(upper-alpha, trust_region),
                       np.minimum(limits.maximum**2/w-1., .25), limit-k, lateral_budget-w*k,
                       steering_rate-rate, 2*acceleration*ds-energy_change,
                       2*braking*ds+energy_change, np.full(clearance.size, np.inf)]
            solver = osqp.OSQP()
            announce('lap_time_qp', 'started', seed=seed, iteration=iteration,
                     cap_s=solver_budget(deadline).get('time_limit'), trust_region_m=trust_region,
                     elapsed_s=time.monotonic()-started)
            try:
                solver.setup(P=h, q=g, A=matrix, l=lo, u=hi, eps_abs=1e-4, eps_rel=1e-4,
                             max_iter=3000, verbose=False, polishing=True,
                             adaptive_rho_interval=50, **solver_budget(deadline))
                result = solver.solve(raise_error=False)
            except Exception as exc:
                history.append(dict(seed=seed, iteration=iteration, exception=str(exc)))
                stop_reason = 'solver exception'
                announce('lap_time_qp', 'failed', seed=seed, iteration=iteration, reason=str(exc))
                break
            qp_completed('lap_time_qp', result, seed=seed, iteration=iteration)
            # An inexact QP can still supply a useful search direction. Only the
            # independently re-evaluated, feasible descent step may be retained.
            if (result.info.status_val not in (1, 2, 7, 8) or result.x is None
                    or not np.isfinite(result.x).all()):
                history.append(dict(seed=seed, iteration=iteration, status=result.info.status))
                stop_reason = 'solver supplied no usable proposal'
                break
            accepted = False
            old_violation = max(0., validation['planned_steering_rate_rad_s']-steering_rate)
            for scale in (1., .5, .25, .125, .0625, .03125, .015625, .0078125):
                if expired(deadline):
                    break
                candidate_alpha = alpha+scale*result.x[:n]
                candidate, valid, seconds, good = assess(
                    candidate_alpha, f'lap-time seed {seed}, iteration {iteration}, scale {scale}')
                if not valid['valid'] or not valid.get('tracking_angle_valid'):
                    extra_critical = rejected_footprints(extra_critical, valid)
                    announce('lap_time_step', 'rejected', seed=seed, iteration=iteration,
                             step_scale=scale, **validation_details(valid))
                    continue
                violation = max(0., valid['planned_steering_rate_rad_s']-steering_rate)
                restoring = old_violation > 1e-6
                if restoring:
                    # Private seed restoration may temporarily sacrifice time;
                    # it is never exported until every tracking constraint passes.
                    gain = old_violation-violation
                    if gain <= 1e-6:
                        announce('lap_time_step', 'rejected', seed=seed, iteration=iteration,
                                 step_scale=scale, reason='steering rate restoration did not improve',
                                 rate_rad_s=valid['planned_steering_rate_rad_s'], limit_rad_s=steering_rate)
                        continue
                else:
                    gain = merit(path, objective)-merit(candidate, seconds)
                    if not good or gain <= 1e-6:
                        announce('lap_time_step', 'rejected', seed=seed, iteration=iteration,
                                 step_scale=scale, reason='tracking limit' if not good else 'no merit improvement',
                                 estimated_lap_s=seconds, merit_gain=gain,
                                 rate_rad_s=valid['planned_steering_rate_rad_s'], limit_rad_s=steering_rate)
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
                announce('lap_time_step', 'accepted', **event)
                if good and objective < best_time:
                    best_path, best_alpha = path, alpha.copy()
                    best_time, best_validation = objective, validation
                    if progress is not None:
                        progress.update(best_path, best_time, best_validation, 'line search')
                accepted = True
                retries = 0
                break
            if (not accepted or gain < 1e-5) and straight_weight:
                announce('lap_time_retry', 'switching_to_time_polish', seed=seed, iteration=iteration)
                time_polish = True
                continue
            if not accepted:
                if retries < 3 and trust_region > .005 and not expired(deadline) and iteration+1 < max_iterations:
                    retries += 1
                    trust_region *= .5
                    announce('lap_time_retry', 'rebuilding_qp', seed=seed, iteration=iteration,
                             retry=retries, maximum_retries=3, trust_region_m=trust_region,
                             learned_footprints=len(extra_critical),
                             reason='all backtracking steps rejected')
                    continue
                stop_reason = 'time budget' if expired(deadline) else f'no validated descent after {retries} QP retries'
                break
            if gain < 1e-5:
                stop_reason = 'converged: small improvement'
                break
        announce('lap_time_seed', 'completed', seed=seed, reason=stop_reason,
                 best_estimated_lap_s=best_time, elapsed_s=time.monotonic()-started)
    reference_knots = corridor.reference.knots
    knot_history = []
    if not expired(deadline):
        if progress is not None:
            progress.set_stage('knot refinement')
        candidate, candidate_alpha, parameterized_corridor, knot_history = optimize_parameterization(
            grid, corridor, smoothing_config, limits, best_alpha,
            smoothing_iterations=min(8, max_iterations), deadline=deadline)
        candidate_time, samples = timed_path(candidate, limits)
        s, _, _, k, velocity, _ = samples
        delta = np.arctan(config.wheelbase*k)
        rate = velocity*abs(np.roll(delta, -1)-np.roll(delta, 1))/(2*(s[1]-s[0]))
        check = validate_path(grid, candidate, config, debug_label='final knot-refined route')
        check.update(planned_steering_rate_rad_s=float(max(rate)),
                     tracking_angle_valid=bool(max(abs(k)) <= limit+1e-6))
        if (check['valid'] and check['tracking_angle_valid'] and max(rate) <= hardware_rate+1e-6
                and candidate_time < best_time):
            best_path, best_alpha, best_time, best_validation = (
                candidate, candidate_alpha, candidate_time, check)
            reference_knots = parameterized_corridor.reference.knots
            announce('knot_result', 'accepted', estimated_lap_s=candidate_time)
        else:
            announce('knot_result', 'rejected', estimated_lap_s=candidate_time,
                     best_estimated_lap_s=best_time, rate_rad_s=float(max(rate)),
                     rate_limit_rad_s=hardware_rate, **validation_details(check))
    if progress is not None:
        progress.update(best_path, best_time, best_validation, 'optimization complete')
    improved = best_time < baseline-1e-4
    announce('lap_time_search', 'completed', reason='time budget' if expired(deadline) else 'search complete',
             best_estimated_lap_s=best_time, elapsed_s=time.monotonic()-started)
    return best_path, best_alpha, dict(
        planner='straight_line_sprint_sqp' if straight_sprint else 'lap_time_lifted_sqp',
        termination='time_budget_retained_best_validated_line' if expired(deadline) else 'search_complete',
        planning_seconds=time.monotonic()-started, search_budget_seconds=max_seconds,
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
