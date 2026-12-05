"""Multistart, multiresolution direct minimum-time optimization on closed tracks.

The 6.5 s target is reporting only: geometry and vehicle constraints are never
changed to meet it. The actual objective is the periodic acceleration/braking
envelope time, with no preference for straightness or minimum curvature.
"""

from dataclasses import replace
import json
import math
import time

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize
from autodrive_roboracer.planning_diagnostics import announce, validation_details
from autodrive_roboracer.corner_exit import corner_exit_seeds

from autodrive_roboracer.lap_time_sqp import optimize_time_line, timed_path
from autodrive_roboracer.minimum_curvature import path_from_offsets
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import (
    PeriodicPath, footprint_offsets, footprint_world, validate_path,
)


def periodic_basis(phase, count):
    """Periodic smooth control basis independent of track frame and direction."""
    knots = np.linspace(0., 1., count+1)
    return CubicSpline(knots, np.vstack((np.eye(count), np.eye(count)[0])),
                       bc_type='periodic')(phase)


def optimize_minimum_time(grid, corridor, config, limits, initial_offsets,
                          steering_limit=.52, steering_rate=1., max_iterations=30,
                          max_seconds=600., target_lap_s=6.5, progress=None):
    if (not math.isfinite(max_seconds) or max_seconds <= 0
            or not math.isfinite(target_lap_s) or target_lap_s <= 0):
        raise ValueError('minimum-time budget and target must be positive and finite')
    started = time.monotonic()
    announce('minimum_time_search', 'started', budget_s=max_seconds, max_iterations=max_iterations)
    limits = replace(limits, strategy='minimum_time')
    # Establish a competitive feasible incumbent before exploring other basins.
    best_path, best_alpha, report = optimize_time_line(
        grid, corridor, config, limits, initial_offsets, steering_limit, steering_rate,
        max_iterations=min(12, max_iterations), steering_rate_fraction=1., max_seconds=.35*max_seconds,
        straight_sprint=True,
        progress=progress)
    corridor = replace(corridor, reference=PeriodicPath(
        corridor.reference.points, np.array(report['reference_knots'])))
    best_time = report['estimated_lap_s']
    best_check = report['validation']
    warm_time = best_time
    history = []
    n = len(best_alpha)
    lateral = config.body_half_width+config.clearance_required
    lower, upper = -corridor.right_width+lateral, corridor.left_width-lateral
    curvature_limit = min(config.curvature_limit, math.tan(steering_limit)/config.wheelbase)
    # Sparse whole-body collocation is a search constraint only. Independent
    # dense validation with the configured full footprint authorizes every export.
    offsets = footprint_offsets(config)[::max(1, len(footprint_offsets(config))//16)]
    corners = np.array([[x, y] for x in (-config.body_rear, config.body_front)
                        for y in (-config.body_half_width, config.body_half_width)])
    offsets = np.unique(np.vstack((offsets, corners)), axis=0)
    t = np.linspace(0., corridor.reference.period, max(256, 3*n), endpoint=False)
    phase = corridor.reference.knots[:-1]/corridor.reference.period

    class BudgetExpired(Exception):
        pass

    class SeedBudgetExpired(Exception):
        pass

    def check_budget():
        if time.monotonic()-started >= max_seconds:
            raise BudgetExpired()

    def retain(alpha, label):
        nonlocal best_path, best_alpha, best_time, best_check
        if (not np.isfinite(alpha).all() or np.any(alpha < lower-1e-6)
                or np.any(alpha > upper+1e-6)):
            announce('direct_candidate', 'rejected', search=label, reason='nonfinite offsets or offset bounds')
            return
        candidate = path_from_offsets(corridor, alpha)
        seconds, samples = timed_path(candidate, limits)
        if seconds >= best_time-1e-5:
            announce('direct_candidate', 'rejected', search=label, reason='no incumbent improvement',
                     estimated_lap_s=seconds, best_estimated_lap_s=best_time)
            return
        s, _, _, curvature, velocity, _ = samples
        delta = np.arctan(config.wheelbase*curvature)
        rate = velocity*abs(np.roll(delta, -1)-np.roll(delta, 1))/(2*(s[1]-s[0]))
        if max(abs(curvature)) > curvature_limit+1e-6 or max(rate) > steering_rate+1e-6:
            announce('direct_candidate', 'rejected', search=label, reason='tracking angle or rate limit',
                     peak_curvature_per_m=float(max(abs(curvature))), curvature_limit_per_m=curvature_limit,
                     rate_rad_s=float(max(rate)), rate_limit_rad_s=steering_rate)
            return
        check = validate_path(grid, candidate, config, debug_label=f'direct search {label}')
        if not check['valid']:
            announce('direct_candidate', 'rejected', search=label, **validation_details(check))
            return
        check.update(planned_steering_rate_rad_s=float(max(rate)), tracking_angle_valid=True)
        event = dict(stage=label, before_s=best_time, estimated_lap_s=seconds,
                     minimum_clearance_m=check['minimum_footprint_clearance_m'])
        history.append(event)
        print(json.dumps(event), flush=True)
        best_path, best_alpha, best_time, best_check = candidate, alpha.copy(), seconds, check
        if progress is not None:
            progress.update(best_path, best_time, best_check, label)

    # Coarse controls move entire corner entries/exits; finer controls refine
    # apex placement. Three starts at the coarse scale explore distinct basins.
    bend = corridor.reference.evaluate(corridor.reference.knots[:-1])[2]
    exit_proposals = corner_exit_seeds(corridor, best_alpha, lower, upper)
    ranked = sorted((timed_path(path_from_offsets(corridor, a), limits)[0], label, a)
                    for label, a in exit_proposals)
    # Reserve time for alternative basins: previously warm-start smoothing could
    # consume the entire budget before any direct minimum-time search ran.
    exit_history = []
    for seconds, label, alpha in ranked:
        if time.monotonic()-started >= max_seconds:
            break
        before = best_time
        retain(alpha, label)
        exit_history.append(dict(proposal=label, estimated_lap_s=seconds,
                                 retained=bool(best_time < before)))
    seeds = [best_alpha.copy(), best_alpha*.5,
             np.clip(best_alpha+.18*np.tanh(bend/.2), lower, upper)]
    seeds += [alpha for _, _, alpha in ranked[:3]]
    termination = 'search_complete'
    try:
        resolutions = sorted(set(min(n, value) for value in (12, 24, 48, 96)))
        for resolution, count in enumerate(resolutions):
            stage_seeds = seeds if count == min(n, 12) else [best_alpha.copy()]
            basis = periodic_basis(phase, count)
            # Precompute geometry responses to reduced controls. Evaluations do
            # not rebuild an n-dimensional spline basis or finite-difference the
            # footprint Jacobian by perturbing every original path knot.
            responses = []
            for axis in range(2):
                values = corridor.normals[:, axis, None]*basis
                spline = CubicSpline(corridor.reference.knots,
                                     np.vstack((values, values[0])), bc_type='periodic')
                responses.append([spline(t, derivative) for derivative in range(3)])
            response = [np.stack([responses[a][d] for a in range(2)], axis=1)
                        for d in range(3)]
            for seed_id, anchor in enumerate(stage_seeds):
                check_budget()
                label = f'{count}_controls_seed_{seed_id}'
                search_started = time.monotonic()
                search_deadline = min(started+max_seconds, search_started+max(
                    .01, (started+max_seconds-search_started)/(len(stage_seeds)-seed_id
                              +int(resolution+1 < len(resolutions)))))
                announce('direct_search', 'started', search=label, controls=count,
                         seed=seed_id, starts_at_resolution=len(stage_seeds),
                         remaining_budget_s=max(0., max_seconds-(search_started-started)))
                if progress is not None:
                    progress.set_stage(label)
                anchor_path = path_from_offsets(corridor, anchor)
                base = [anchor_path.spline(t, d) for d in range(3)]
                cache_x = cache_value = None

                def evaluate(x):
                    nonlocal cache_x, cache_value
                    check_budget()
                    if time.monotonic() >= search_deadline:
                        raise SeedBudgetExpired()
                    if cache_x is not None and np.array_equal(cache_x, x):
                        return cache_value
                    p, tangent, second = [base[d]+response[d]@x for d in range(3)]
                    norm = np.linalg.norm(tangent, axis=1)
                    k = (tangent[:, 0]*second[:, 1]-tangent[:, 1]*second[:, 0])/np.maximum(norm, 1e-8)**3
                    ds = np.maximum(np.linalg.norm(np.roll(p, -1, axis=0)-p, axis=1), 1e-8)
                    s = np.r_[0., np.cumsum(ds[:-1])]
                    v = speed_profile(s, k, float(ds.sum()), limits)
                    seconds = float(np.sum(2*ds/(v+np.roll(v, -1))))
                    body = footprint_world(p, np.arctan2(tangent[:, 1], tangent[:, 0]), offsets)
                    clearance = np.min(grid.clearance(body), axis=1)
                    alpha = anchor+basis@x
                    constraints = np.r_[alpha-lower, upper-alpha, curvature_limit-k,
                                        curvature_limit+k, clearance-config.clearance_required,
                                        norm-.05]
                    cache_x, cache_value = x.copy(), (seconds, constraints, alpha)
                    return cache_value

                def callback(x):
                    if not np.isfinite(x).all():
                        announce('direct_candidate', 'rejected', search=label, reason='nonfinite solver proposal')
                        return
                    _, constraints, alpha = evaluate(x)
                    if constraints.min() >= -1e-6:
                        retain(alpha, label)
                    else:
                        announce('direct_candidate', 'rejected', search=label,
                                 reason='collocation constraints', minimum_constraint=float(constraints.min()))

                try:
                    result = minimize(lambda x: evaluate(x)[0], np.zeros(count), method='SLSQP',
                                      bounds=[(-.6, .6)]*count,
                                      constraints=[dict(type='ineq', fun=lambda x: evaluate(x)[1])],
                                      callback=callback,
                                      options=dict(maxiter=max_iterations, ftol=2e-6, eps=2e-5))
                    callback(result.x)
                except SeedBudgetExpired:
                    history.append(dict(stage=label, termination='basin time share'))
                    continue
                history.append(dict(stage=label, solver_success=bool(result.success),
                                    solver_message=str(result.message), evaluations=int(result.nfev)))
                announce('direct_search', 'completed', search=label, success=bool(result.success),
                         reason=str(result.message), evaluations=int(result.nfev),
                         elapsed_s=time.monotonic()-search_started, best_estimated_lap_s=best_time)
    except BudgetExpired:
        termination = 'time_budget_retained_best_validated_line'
        announce('direct_search', 'stopped', reason='time budget', elapsed_s=time.monotonic()-started)
    announce('minimum_time_search', 'completed', reason=termination,
             best_estimated_lap_s=best_time, elapsed_s=time.monotonic()-started)
    report.update(planner='multistart_direct_minimum_time', estimated_lap_s=best_time,
                  search_budget_seconds=max_seconds, warm_start_search_budget_seconds=.35*max_seconds,
                  optimized=bool(best_time < report['baseline_estimated_lap_s']-1e-4),
                  fallback_used=bool(best_time >= report['baseline_estimated_lap_s']-1e-4),
                  improvement_fraction=1-best_time/report['baseline_estimated_lap_s'],
                  warm_start_estimated_lap_s=warm_time, target_lap_s=target_lap_s,
                  target_reached_in_model=bool(best_time <= target_lap_s),
                  target_gap_s=max(0., best_time-target_lap_s), validation=best_check,
                  direct_search=history, corner_exit_proposals=exit_history, termination=termination,
                  planning_seconds=time.monotonic()-started,
                  limitation='local multistart search; target is not a simulator-time guarantee')
    return best_path, best_alpha, report
