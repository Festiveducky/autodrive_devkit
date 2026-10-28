"""Generate a time-improving seed by smoothing steering variation along a corridor."""

from dataclasses import replace
import time as clock

import numpy as np
import osqp
from scipy import sparse

from autodrive_roboracer.minimum_curvature import linearization, path_from_offsets
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import (
    PeriodicPath, footprint_offsets, footprint_world, validate_path,
)
from autodrive_roboracer.track_planning import arc_samples
from autodrive_roboracer.planning_budget import expired, solver_budget
from autodrive_roboracer.planning_diagnostics import announce, validation_details, qp_completed


def profile_time(path, limits):
    s, _, _, k, length = arc_samples(path, .04)
    v = speed_profile(s, k, length, limits)
    return float(np.sum(2*np.diff(np.r_[s, length])/(v+np.roll(v, -1))))


def rejected_footprints(previous, check):
    """Remember dense clearance witnesses that the coarser QP missed."""
    if (check.get('minimum_footprint_clearance_m', float('inf'))
            >= check.get('required_clearance_m', 0.)):
        return previous
    witnesses = check['critical_footprints']+previous
    unique = {(item['parameter'], *item['body_offset']): item for item in witnesses}
    return list(unique.values())[:24]


def optimize_parameterization(grid, corridor, config, limits, initial, cycles=2,
                              smoothing_iterations=8, deadline=None):
    """Redistribute the interpolation knots using the actual racing-line chords.

    Fixed centerline knots can introduce steering-rate artifacts after offsets
    change the distances between nodes. Each outer step freezes a new basis;
    existing analytic spline Jacobians remain exact within its smoothing QPs.
    Node positions, corridor rays and bounds are preserved during redistribution.
    """
    alpha = np.array(initial, copy=True)
    path = path_from_offsets(corridor, alpha)
    seconds = profile_time(path, limits)
    if not validate_path(grid, path, config)['valid']:
        raise ValueError('parameterization requires a validated source path')
    history = []
    started = clock.monotonic()
    reason = 'cycle limit'
    announce('knot_refinement', 'started', cycles=cycles, estimated_lap_s=seconds)
    for cycle in range(cycles):
        if expired(deadline):
            reason = 'time budget'
            break
        chords = PeriodicPath(path.points).knots
        chords *= corridor.reference.period/chords[-1]
        candidates = []
        for blend in (1., .75, .5, .25, .125, .0625):
            if expired(deadline):
                break
            knots = corridor.reference.knots+blend*(chords-corridor.reference.knots)
            candidate_corridor = replace(corridor, reference=PeriodicPath(
                corridor.reference.points, knots))
            candidate = path_from_offsets(candidate_corridor, alpha)
            check = validate_path(grid, candidate, config)
            if not check['valid']:
                announce('knot_candidate', 'rejected', cycle=cycle, blend=blend,
                         **validation_details(check))
                continue
            candidate_time = profile_time(candidate, limits)
            if candidate_time < seconds-1e-5:
                candidates.append((candidate_time, blend, candidate_corridor, candidate))
                announce('knot_candidate', 'feasible_improvement', cycle=cycle, blend=blend,
                         estimated_lap_s=candidate_time, improvement_s=seconds-candidate_time)
            else:
                announce('knot_candidate', 'rejected', cycle=cycle, blend=blend,
                         reason='no lap-time improvement', estimated_lap_s=candidate_time)
        if not candidates:
            reason = 'time budget' if expired(deadline) else 'all knot blends rejected'
            break
        before = seconds
        seconds, blend, corridor, path = min(candidates, key=lambda item: item[0])
        event = dict(cycle=cycle, blend=blend, before_s=before, redistributed_s=seconds)
        for power in (2., 4.):
            alpha, steps = smooth_steering_seed(
                grid, corridor, config, limits, alpha, iterations=smoothing_iterations,
                power=power, deadline=deadline)
            event['quadratic' if power == 2. else 'quartic'] = steps
        path = path_from_offsets(corridor, alpha)
        seconds = profile_time(path, limits)
        event['after_s'] = seconds
        history.append(event)
        announce('knot_refinement', 'accepted', cycle=cycle, blend=blend,
                 before_s=before, estimated_lap_s=seconds)
    announce('knot_refinement', 'completed', reason=reason, estimated_lap_s=seconds,
             elapsed_s=clock.monotonic()-started)
    return path, alpha, corridor, history


def smooth_steering_seed(grid, corridor, config, limits, initial, iterations=12, power=2.,
                         deadline=None, on_candidate=None):
    """Keep only dense-safe steps that reduce actual periodic envelope lap time.

    Minimize integral |d(delta)/ds|^power ds, where delta=atan(L*kappa).
    This suppresses expensive steering reversals without treating a named part of
    a track specially. Smoothing alone is not the acceptance objective: lap time is.
    """
    if not np.isfinite(power) or not 2 <= power <= 8:
        raise ValueError('steering smoothing power must be between two and eight')
    alpha = np.array(initial, dtype=float, copy=True)
    n = len(alpha)
    t = np.linspace(0., corridor.reference.period, 4*n, endpoint=False)
    lateral = config.body_half_width+config.clearance_required
    lower, upper = -corridor.right_width+lateral, corridor.left_width-lateral

    def assess(value, label=None):
        path = path_from_offsets(corridor, value)
        return path, validate_path(grid, path, config, debug_label=label), profile_time(path, limits)

    path, validation, seconds = assess(alpha)
    if not validation['valid']:
        announce('steering_smoothing', 'skipped', power=power, **validation_details(validation))
        return alpha, []
    history = []
    started = clock.monotonic()
    trust_region, retries = config.trust_region, 0
    extra_critical = []
    reason = 'iteration limit'
    announce('steering_smoothing', 'started', power=power, estimated_lap_s=seconds,
             max_iterations=iterations)
    for iteration in range(iterations):
        if expired(deadline):
            reason = 'time budget'
            break
        k, j, speed, b, jyaw = linearization(corridor, alpha, t)
        delta = np.arctan(config.wheelbase*k)
        jd = config.wheelbase*j/(1+(config.wheelbase*k[:, None])**2)
        ds = speed*corridor.reference.period/len(t)
        residual = (np.roll(delta, -1)-delta)/np.sqrt(ds)
        jacobian = (np.roll(jd, -1, axis=0)-jd)/np.sqrt(ds[:, None])
        # IRLS for higher powers targets isolated rate spikes, which an integral
        # squared penalty can leave behind even though they dominate lap time.
        weight = np.maximum(abs(residual)/np.sqrt(ds), .01)**(power-2)
        weight /= max(float(weight.mean()), 1e-12)
        h = 2*jacobian.T@(weight[:, None]*jacobian)+np.eye(n)*1e-3
        g = 2*jacobian.T@(weight*residual)
        points, heading, _, _ = path.evaluate(t)
        offsets = footprint_offsets(config)
        body = footprint_world(points, heading, offsets)
        clearance, gradient = grid.clearance(body), grid.gradient(body)
        co, si = np.cos(heading)[:, None], np.sin(heading)[:, None]
        dx = -si*offsets[:, 0]-co*offsets[:, 1]
        dy = co*offsets[:, 0]-si*offsets[:, 1]
        jc = ((gradient[:, :, 0, None]*corridor.normals[:, 0]
               + gradient[:, :, 1, None]*corridor.normals[:, 1])*b[:, None, :]
              + (gradient[:, :, 0]*dx+gradient[:, :, 1]*dy)[:, :, None]
              * jyaw[:, None, :]).reshape(-1, n)
        dclear = clearance.ravel()
        critical = validation['critical_footprints']+extra_critical
        if critical:
            tc = np.array([item['parameter'] for item in critical])
            body_offsets = np.array([item['body_offset'] for item in critical])
            _, _, _, bc, jy = linearization(corridor, alpha, tc)
            pc, hc, _, _ = path.evaluate(tc)
            co, si = np.cos(hc), np.sin(hc)
            dx = -si*body_offsets[:, 0]-co*body_offsets[:, 1]
            dy = co*body_offsets[:, 0]-si*body_offsets[:, 1]
            world = pc+np.c_[co*body_offsets[:, 0]-si*body_offsets[:, 1],
                             si*body_offsets[:, 0]+co*body_offsets[:, 1]]
            grad = grid.gradient(world)
            extra = ((grad[:, 0, None]*corridor.normals[:, 0]
                      + grad[:, 1, None]*corridor.normals[:, 1])*bc
                     + (grad[:, 0]*dx+grad[:, 1]*dy)[:, None]*jy)
            jc = np.vstack((jc, extra))
            dclear = np.r_[dclear, grid.clearance(world)]
        jc[abs(jc) < 1e-8] = 0.
        matrix = sparse.vstack((sparse.eye(n), sparse.csc_matrix(j),
                                sparse.csc_matrix(jc)), format='csc')
        lo = np.r_[np.maximum(lower-alpha, -trust_region),
                   -config.curvature_limit-k, config.clearance_required-dclear]
        hi = np.r_[np.minimum(upper-alpha, trust_region),
                   config.curvature_limit-k, np.full(len(dclear), np.inf)]
        scale = max(1., np.max(np.diag(h)))
        solver = osqp.OSQP()
        announce('smoothing_qp', 'started', power=power, iteration=iteration,
                 cap_s=solver_budget(deadline).get('time_limit'), trust_region_m=trust_region)
        solver.setup(P=sparse.csc_matrix(h/scale), q=g/scale, A=matrix, l=lo, u=hi,
                     eps_abs=1e-6, eps_rel=1e-6, max_iter=10000, verbose=False,
                     polishing=True, adaptive_rho_interval=50, **solver_budget(deadline))
        result = solver.solve(raise_error=False)
        qp_completed('smoothing_qp', result, power=power, iteration=iteration)
        allowed = (1, 2) if deadline is None else (1, 2, 7, 8)
        if (result.info.status_val not in allowed or result.x is None
                or np.shape(result.x) != (n,) or not np.isfinite(result.x).all()):
            reason = 'solver supplied no usable proposal'
            break
        accepted = False
        for step in (1., .5, .25, .125, .0625, .03125, .015625):
            if expired(deadline):
                break
            proposed = alpha+step*result.x
            if np.any(proposed < lower-1e-6) or np.any(proposed > upper+1e-6):
                announce('smoothing_step', 'rejected', power=power, iteration=iteration,
                         step_scale=step, reason='offset bounds')
                continue
            candidate, check, time = assess(
                proposed, f'smoothing power {power}, iteration {iteration}, scale {step}')
            if not check['valid'] or time >= seconds-1e-5:
                extra_critical = rejected_footprints(extra_critical, check)
                announce('smoothing_step', 'rejected', power=power, iteration=iteration,
                         step_scale=step, reason='geometry validation' if not check['valid'] else 'no lap-time improvement',
                         estimated_lap_s=time, **validation_details(check))
                continue
            history.append(dict(iteration=iteration, power=power, before_s=seconds, after_s=time,
                                step=step))
            announce('steering_smoothing', 'accepted', **history[-1])
            alpha, path, validation, seconds = proposed, candidate, check, time
            if on_candidate is not None:
                on_candidate(alpha)
            accepted = True
            retries = 0
            break
        if not accepted:
            if retries < 3 and trust_region > .005 and not expired(deadline) and iteration+1 < iterations:
                retries += 1
                trust_region *= .5
                announce('smoothing_retry', 'rebuilding_qp', power=power, iteration=iteration,
                         retry=retries, maximum_retries=3, trust_region_m=trust_region,
                         learned_footprints=len(extra_critical),
                         reason='all backtracking steps rejected')
                continue
            reason = 'time budget' if expired(deadline) else f'no validated descent after {retries} QP retries'
            break
    announce('steering_smoothing', 'completed', power=power, reason=reason,
             estimated_lap_s=seconds, elapsed_s=clock.monotonic()-started)
    return alpha, history
