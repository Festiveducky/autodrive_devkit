"""Periodic spatial optimal control: jointly choose line and squared speed.

Rear-axle kinematic model, with acceleration eliminated exactly from
w[j] = w[i] + 2*a[i]*ds[i]. Steering is atan(wheelbase*curvature).
Every segment, including last -> first, has time, grip and slew constraints.
This is an offline local NLP, not a global optimum or an identified tire model.
"""

from dataclasses import replace
import math
import time

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize

from autodrive_roboracer.minimum_time import optimize_minimum_time, periodic_basis
from autodrive_roboracer.minimum_curvature import path_from_offsets
from autodrive_roboracer.lap_time_sqp import timed_path
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import (
    PeriodicPath, footprint_offsets, footprint_world, validate_path,
)
from autodrive_roboracer.planning_diagnostics import announce


def segment_dynamics(points, curvature, squared_speed, wheelbase, distances=None):
    """Exact constant-acceleration spatial transcription on a closed polygon."""
    ds = (np.maximum(np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1), 1e-9)
          if distances is None else np.asarray(distances))
    w = np.asarray(squared_speed)
    v = np.sqrt(np.maximum(w, 1e-12))
    dt = 2*ds/(v+np.roll(v, -1))
    acceleration = (np.roll(w, -1)-w)/(2*ds)
    delta = np.arctan(wheelbase*curvature)
    # Conservative endpoint grip / steering bounds agree with sprint_envelope.
    lateral = np.maximum(w, np.roll(w, -1))*np.maximum(abs(curvature), abs(np.roll(curvature, -1)))
    slew = np.maximum(v, np.roll(v, -1))*abs(np.roll(delta, -1)-delta)/ds
    return ds, dt, acceleration, lateral, slew


def optimize_nonlinear_lap(grid, corridor, config, limits, initial_offsets,
                           steering_limit=.52, steering_rate=1., max_iterations=30,
                           max_seconds=600., target_lap_s=6.5, progress=None):
    if not math.isfinite(max_seconds) or max_seconds <= 0:
        raise ValueError('nonlinear planning budget must be positive and finite')
    started = time.monotonic()
    limits = replace(limits, strategy='nonlinear_ocp')
    # Preserve a validated incumbent even if the NLP times out or is infeasible.
    best_path, best_alpha, report = optimize_minimum_time(
        grid, corridor, config, limits, initial_offsets, steering_limit, steering_rate,
        max_iterations=max_iterations, max_seconds=.35*max_seconds,
        target_lap_s=target_lap_s, progress=progress)
    corridor = replace(corridor, reference=PeriodicPath(
        corridor.reference.points, np.asarray(report['reference_knots'])))
    warm_time = best_time = report['estimated_lap_s']
    best_check = report['validation']
    margin = config.body_half_width+config.clearance_required
    lower, upper = -corridor.right_width+margin, corridor.left_width-margin
    curvature_limit = min(config.curvature_limit, math.tan(steering_limit)/config.wheelbase)
    grip = limits.friction*9.81*limits.grip_fraction
    lateral_limit = min(limits.lateral_acceleration, grip)
    rate_limit = min(steering_rate, limits.steering_rate or steering_rate)*limits.steering_rate_fraction
    n = min(256, max(96, 2*len(best_alpha)))
    t = np.linspace(0., corridor.reference.period, n, endpoint=False)
    phase = corridor.reference.knots[:-1]/corridor.reference.period
    # Include all corners and perimeter samples; dense validation remains final.
    body_offsets = footprint_offsets(config)
    events = []
    termination = 'search_complete'

    class BudgetExpired(Exception):
        pass

    def check_budget():
        if time.monotonic()-started >= max_seconds:
            raise BudgetExpired()

    try:
        for count in (12, 24):
            check_budget()
            count = min(count, len(best_alpha))
            basis = periodic_basis(phase, count)
            anchor = best_alpha.copy()
            anchor_path = path_from_offsets(corridor, anchor)
            base = [anchor_path.spline(t, d) for d in range(3)]
            responses = []
            for axis in range(2):
                values = corridor.normals[:, axis, None]*basis
                spline = CubicSpline(corridor.reference.knots,
                                     np.vstack((values, values[0])), bc_type='periodic')
                responses.append([spline(t, d) for d in range(3)])
            response = [np.stack([responses[a][d] for a in range(2)], axis=1) for d in range(3)]
            points, heading, curvature, _ = anchor_path.evaluate(t)
            ds = np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1)
            s = np.r_[0., np.cumsum(ds[:-1])]
            v = speed_profile(s, curvature, float(ds.sum()), limits)
            # Dimensionless squared-speed decisions improve SLSQP scaling.
            scale = limits.maximum**2
            x0 = np.r_[np.zeros(count), v*v/scale]
            cache_x = cache = geometry_x = geometry = None
            label = f'nonlinear_ocp_{count}'
            announce(label, 'started', speed_states=n, path_controls=count)
            if progress is not None:
                progress.set_stage(label)

            def evaluate(x):
                nonlocal cache_x, cache, geometry_x, geometry
                check_budget()
                if cache_x is not None and np.array_equal(x, cache_x):
                    return cache
                # Speed-state finite differences leave the geometry unchanged.
                # Avoid repeating all full-body map queries for those columns.
                if geometry_x is None or not np.array_equal(x[:count], geometry_x):
                    p, tangent, second = [base[d]+response[d]@x[:count] for d in range(3)]
                    norm = np.linalg.norm(tangent, axis=1)
                    k = (tangent[:, 0]*second[:, 1]-tangent[:, 1]*second[:, 0])/np.maximum(norm, 1e-8)**3
                    alpha = anchor+basis@x[:count]
                    body = footprint_world(p, np.arctan2(tangent[:, 1], tangent[:, 0]), body_offsets)
                    clearance = np.min(grid.clearance(body), axis=1)
                    cap = (np.where(abs(k) >= .05, limits.maximum_turn_speed, limits.maximum)
                           if limits.maximum_turn_speed is not None else limits.maximum)
                    geometry_x, geometry = x[:count].copy(), (p, norm, k, alpha, clearance, cap)
                p, norm, k, alpha, clearance, cap = geometry
                w = x[count:]*scale
                _, dt, acc, lateral, slew = segment_dynamics(p, k, w, config.wheelbase)
                constraints = np.r_[alpha-lower, upper-alpha,
                    (curvature_limit-abs(k))/curvature_limit,
                    clearance-config.clearance_required, norm-.05,
                    (cap**2-w)/scale,
                    (lateral_limit-lateral)/lateral_limit,
                    (limits.acceleration-acc)/limits.acceleration,
                    (limits.deceleration+acc)/limits.deceleration,
                    1-(acc*acc+lateral*lateral)/(grip*grip),
                    (rate_limit-slew)/rate_limit]
                cache_x, cache = x.copy(), (float(dt.sum()), constraints, alpha)
                return cache

            def retain(x):
                nonlocal best_path, best_alpha, best_time, best_check
                if not np.isfinite(x).all():
                    return
                seconds, constraints, alpha = evaluate(x)
                if constraints.min() < -1e-6:
                    return
                candidate = path_from_offsets(corridor, alpha)
                dense_time, samples = timed_path(candidate, limits)
                if dense_time >= best_time-1e-5:
                    return
                s, xy, _, k, velocity, length = samples
                _, _, acc, lat, slew = segment_dynamics(
                    xy, k, velocity**2, config.wheelbase, np.diff(np.r_[s, length]))
                delta = np.arctan(config.wheelbase*k)
                central_slew = velocity*abs(np.roll(delta, -1)-np.roll(delta, 1))/(2*(s[1]-s[0]))
                if (max(abs(k)) > curvature_limit+1e-6 or max(slew) > rate_limit+1e-6
                        or max(central_slew) > rate_limit+1e-6
                        or max(acc) > limits.acceleration+1e-5
                        or min(acc) < -limits.deceleration-1e-5
                        or max(acc*acc+lat*lat) > grip*grip+1e-4):
                    return
                check = validate_path(grid, candidate, config, debug_label=label)
                if not check['valid']:
                    return
                check.update(planned_steering_rate_rad_s=float(max(slew)), tracking_angle_valid=True)
                events.append(dict(stage=label, collocation_lap_s=seconds,
                                   before_s=best_time, estimated_lap_s=dense_time))
                best_path, best_alpha, best_time, best_check = candidate, alpha.copy(), dense_time, check
                announce(label, 'improved', estimated_lap_s=dense_time)
                if progress is not None:
                    progress.update(best_path, best_time, best_check, label)

            result = minimize(lambda x: evaluate(x)[0], x0, method='SLSQP',
                bounds=[(-.4, .4)]*count+[(.01/scale, 1.)]*n,
                constraints=[dict(type='ineq', fun=lambda x: evaluate(x)[1])],
                callback=retain, options=dict(maxiter=max_iterations, ftol=2e-6, eps=1e-6))
            retain(result.x)
            events.append(dict(stage=label, solver_success=bool(result.success),
                               solver_message=str(result.message), evaluations=int(result.nfev)))
    except BudgetExpired:
        termination = 'time_budget_retained_best_validated_line'
    report.update(planner='periodic_spatial_nonlinear_optimal_control', generator='nonlinear_ocp',
        velocity_limits=vars(limits).copy(), estimated_lap_s=best_time,
        nonlinear_warm_start_estimated_lap_s=warm_time, nonlinear_search=events,
        optimized=bool(best_time < report['baseline_estimated_lap_s']-1e-4),
        fallback_used=bool(best_time >= report['baseline_estimated_lap_s']-1e-4),
        improvement_fraction=1-best_time/report['baseline_estimated_lap_s'],
        target_reached_in_model=bool(best_time <= target_lap_s), target_gap_s=max(0., best_time-target_lap_s),
        validation=best_check, termination=termination, planning_seconds=time.monotonic()-started,
        periodic_boundary='all states and controls close last-to-first; no zero-speed boundary',
        limitation='local kinematic NLP; envelope revalidated densely; tire and actuator limits remain priors')
    announce('nonlinear_ocp', 'completed', estimated_lap_s=best_time, reason=termination)
    return best_path, best_alpha, report
