"""Sequential convex QPs for a periodic, footprint-constrained geometric line."""

import numpy as np
import osqp
from scipy import sparse
from scipy.interpolate import CubicSpline

from autodrive_roboracer.track_geometry import (
    PeriodicPath, footprint_offsets, footprint_world, validate_path,
)


def path_from_offsets(corridor, alpha):
    return PeriodicPath(corridor.reference.points + corridor.normals*alpha[:, None],
                        corridor.reference.knots)


def linearization(corridor, alpha, t):
    """Exact derivative of spline curvature with respect to nodal lateral offsets."""
    ref = corridor.reference
    n = len(alpha)
    basis = CubicSpline(ref.knots, np.vstack((np.eye(n), np.eye(n)[0])), bc_type='periodic')
    b, d, dd = basis(t), basis(t, 1), basis(t, 2)
    x, y = (ref.points + corridor.normals*alpha[:, None]).T
    u, v, a, c = d@x, d@y, dd@x, dd@y
    du, dv = d*corridor.normals[:, 0], d*corridor.normals[:, 1]
    da, dc = dd*corridor.normals[:, 0], dd*corridor.normals[:, 1]
    squared = u*u+v*v
    if squared.min() < 1e-8:
        raise ValueError('offset curve approaches a cusp')
    numerator = u*c-v*a
    curvature = numerator/squared**1.5
    jacobian = ((du*c[:, None]+u[:, None]*dc-dv*a[:, None]-v[:, None]*da)
                / squared[:, None]**1.5
                - 3*numerator[:, None]*(u[:, None]*du+v[:, None]*dv)
                / squared[:, None]**2.5)
    yaw_jacobian = (u[:, None]*dv-v[:, None]*du)/squared[:, None]
    return curvature, jacobian, np.sqrt(squared), b, yaw_jacobian


def optimize_line(grid, corridor, config):
    """Return a validated local minimum candidate or a validated centerline fallback.

    This minimizes integral curvature squared, not lap time; it does not claim a
    global optimum. A later planner can return another PeriodicPath on this corridor.
    """
    ref = corridor.reference
    baseline = validate_path(grid, ref, config)
    if not validate_path(grid, ref, config, require_steering=False)['valid']:
        raise ValueError('reference footprint is unsafe; no conservative planning fallback')
    n = len(ref.points)
    alpha = np.zeros(n)
    lateral_margin = config.body_half_width + config.clearance_required
    lower, upper = -corridor.right_width+lateral_margin, corridor.left_width-lateral_margin
    if np.any(lower > 0) or np.any(upper < 0):
        raise ValueError('corridor too narrow for the configured car and uncertainty margins')
    t = np.linspace(0, ref.period, n*2, endpoint=False)
    offsets = footprint_offsets(config)
    history = []
    path = ref
    objective = ref.objective()
    validation = baseline
    termination = 'iteration_limit'
    for iteration in range(config.max_iterations):
        k, j, speed, b, jyaw = linearization(corridor, alpha, t)
        weights = speed*ref.period/len(t)
        h = 2*j.T@(weights[:, None]*j) + np.eye(n)*2e-5
        g = 2*j.T@(weights*k)
        points, heading, _, _ = path.evaluate(t)
        body = footprint_world(points, heading, offsets)
        clearance = grid.clearance(body)
        gradient = grid.gradient(body)
        c, s = np.cos(heading)[:, None], np.sin(heading)[:, None]
        dx_yaw = -s*offsets[:, 0]-c*offsets[:, 1]
        dy_yaw = c*offsets[:, 0]-s*offsets[:, 1]
        jclear = ((gradient[:, :, 0, None]*corridor.normals[:, 0]
                   + gradient[:, :, 1, None]*corridor.normals[:, 1])*b[:, None, :]
                  + (gradient[:, :, 0]*dx_yaw+gradient[:, :, 1]*dy_yaw)[:, :, None]
                  * jyaw[:, None, :]).reshape(-1, n)
        # Drop numerically irrelevant global tails of the periodic spline basis.
        jclear[np.abs(jclear) < 1e-8] = 0
        dclear = clearance.ravel()
        critical = validation['critical_footprints']
        if critical:
            tc = np.array([item['parameter'] for item in critical])
            body_offsets = np.array([item['body_offset'] for item in critical])
            _, _, _, bc, jangle = linearization(corridor, alpha, tc)
            pc, hc, _, _ = path.evaluate(tc)
            co, si = np.cos(hc), np.sin(hc)
            dx = -si*body_offsets[:, 0]-co*body_offsets[:, 1]
            dy = co*body_offsets[:, 0]-si*body_offsets[:, 1]
            world = pc+np.column_stack((co*body_offsets[:, 0]-si*body_offsets[:, 1],
                                       si*body_offsets[:, 0]+co*body_offsets[:, 1]))
            grad = grid.gradient(world)
            jc = ((grad[:, 0, None]*corridor.normals[:, 0]
                   + grad[:, 1, None]*corridor.normals[:, 1])*bc
                  + (grad[:, 0]*dx+grad[:, 1]*dy)[:, None]*jangle)
            jclear = np.vstack((jclear, jc))
            dclear = np.r_[dclear, grid.clearance(world)]
        limit = config.curvature_limit
        matrix = sparse.vstack([sparse.eye(n), sparse.csc_matrix(j), sparse.csc_matrix(jclear)],
                               format='csc')
        lo = np.r_[np.maximum(lower-alpha, -config.trust_region), -limit-k,
                   config.clearance_required-dclear]
        hi = np.r_[np.minimum(upper-alpha, config.trust_region), limit-k,
                   np.full(len(dclear), np.inf)]
        solver = osqp.OSQP()
        try:
            solver.setup(P=sparse.csc_matrix(h), q=g, A=matrix, l=lo, u=hi,
                         eps_abs=1e-6, eps_rel=1e-6, max_iter=20000,
                         verbose=False, polishing=True)
            solution = solver.solve(raise_error=False)
        except Exception as exc:
            history.append({'iteration': iteration, 'status': f'solver exception: {exc}'})
            termination = 'QP exception; retained last validated line'
            break
        if solution.info.status_val != 1:
            history.append({'iteration': iteration, 'status': solution.info.status})
            termination = 'QP failed; retained last validated line'
            break
        accepted = False
        for scale in (1., .5, .25, .125, .0625, .03125, .015625):
            candidate_alpha = alpha + scale*solution.x
            candidate = path_from_offsets(corridor, candidate_alpha)
            trial_objective = candidate.objective()
            if trial_objective >= objective - 1e-9:
                continue
            trial_validation = validate_path(grid, candidate, config)
            if not trial_validation['valid']:
                continue
            gain = objective-trial_objective
            alpha, path, validation = candidate_alpha, candidate, trial_validation
            objective = trial_objective
            history.append({'iteration': iteration, 'status': 'accepted',
                            'objective': objective, 'step_scale': scale,
                            'max_step_m': float(np.max(np.abs(scale*solution.x)))})
            accepted = True
            break
        if not accepted:
            termination = 'no validated descent step'
            break
        if gain < 1e-5:
            termination = 'objective improvement tolerance'
            break
    improved = objective < ref.objective()*(1-1e-4)
    if not validation['valid']:
        raise ValueError('no steering-feasible validated line; review corridor/vehicle limits')
    return path, alpha, {'planner': 'minimum_curvature_sqp',
                         'optimized': bool(improved), 'fallback_used': not bool(improved),
                         'reference_objective': ref.objective(), 'optimized_objective': objective,
                         'improvement_fraction': 1-objective/ref.objective(),
                         'validation': validation, 'reference_validation': baseline,
                         'iterations': history,
                         'termination': termination,
                         'limitation': ('Locally optimized curvature; '
                                        'no global optimum or lap-time claim.')}
