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
    if baseline['self_intersection'] or baseline['seam_error'] >= 1e-7:
        raise ValueError('reference topology is unsafe; no conservative planning fallback')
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
    restoration_guard = 0.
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
        footprint_restoring = (validation['minimum_footprint_clearance_m']
                               < config.clearance_required)
        steering_restoring = not validation['steering_valid']
        restoring = footprint_restoring or steering_restoring
        previous_peak = validation['peak_curvature_per_m']
        # A reference can need footprint repair before curvature descent. Every
        # accepted iterate must pass dense footprint validation; steering can be
        # restored over several private steps. Only a fully valid line is returned.
        limit = (max(.99*config.curvature_limit, .95*previous_peak)
                 if steering_restoring else config.curvature_limit)
        matrix = sparse.vstack([sparse.eye(n), sparse.csc_matrix(j), sparse.csc_matrix(jclear)],
                               format='csc')
        lo = np.r_[np.maximum(lower-alpha, -config.trust_region), -limit-k,
                   config.clearance_required+(restoration_guard if restoring else 0.)
                   - dclear]
        hi = np.r_[np.minimum(upper-alpha, config.trust_region), limit-k,
                   np.full(len(dclear), np.inf)]
        solver = osqp.OSQP()
        try:
            # Curvature derivatives grow as nodal spacing shrinks. Normalize the
            # objective (not the geometric constraints) so an equivalent QP does
            # not stall on a large, arbitrary objective-unit dual residual.
            objective_scale = max(1., float(np.max(np.diag(h))))
            solver.setup(P=sparse.csc_matrix(h/objective_scale), q=g/objective_scale,
                         A=matrix, l=lo, u=hi,
                         eps_abs=1e-6, eps_rel=1e-6, max_iter=20000,
                         verbose=False, polishing=True, adaptive_rho_interval=50)
            solution = solver.solve(raise_error=False)
        except Exception as exc:
            history.append({'iteration': iteration, 'status': f'solver exception: {exc}'})
            termination = 'QP exception; retained last validated line'
            break
        # An approximate QP solution is only a proposal: the dense nonlinear
        # footprint/curvature validator below decides whether it can be used.
        if (solution.info.status_val not in (1, 2)
                or np.shape(solution.x) != (n,) or not np.isfinite(solution.x).all()):
            history.append({'iteration': iteration, 'status': solution.info.status})
            termination = 'QP failed; retained last validated line'
            break
        accepted = False
        best_trial = None
        steering_trial = None
        for scale in (1., .5, .25, .125, .0625, .03125, .015625):
            candidate_alpha = alpha + scale*solution.x
            if np.any(candidate_alpha < lower-1e-5) or np.any(candidate_alpha > upper+1e-5):
                continue
            candidate = path_from_offsets(corridor, candidate_alpha)
            trial_objective = candidate.objective()
            if not restoring and trial_objective >= objective - 1e-9:
                continue
            trial_validation = validate_path(grid, candidate, config,
                                             require_steering=not restoring)
            if (best_trial is None or trial_validation['minimum_footprint_clearance_m']
                    > best_trial['minimum_footprint_clearance_m']):
                best_trial = trial_validation
            if (steering_restoring and not trial_validation['self_intersection']
                    and trial_validation['minimum_footprint_clearance_m']
                    > config.clearance_required-config.trust_region
                    and trial_validation['peak_curvature_per_m'] < previous_peak-1e-6
                    and (steering_trial is None or trial_validation['peak_curvature_per_m']
                         < steering_trial['peak_curvature_per_m'])):
                steering_trial = trial_validation
            if not trial_validation['valid']:
                continue
            if (steering_restoring and not footprint_restoring
                    and trial_validation['peak_curvature_per_m'] >= previous_peak-1e-6):
                continue
            # This validator used relaxed steering solely for the private step.
            # The public validation flag always includes the physical limit.
            trial_validation = validate_path(grid, candidate, config)
            gain = objective-trial_objective
            alpha, path, validation = candidate_alpha, candidate, trial_validation
            objective = trial_objective
            history.append({'iteration': iteration, 'status': 'accepted',
                            'phase': ('footprint_restoration' if footprint_restoring else
                                      'curvature_restoration' if restoring else 'descent'),
                            'objective': objective, 'step_scale': scale,
                            'max_step_m': float(np.max(np.abs(scale*solution.x)))})
            accepted = True
            break
        if not accepted:
            repair_trial = steering_trial if steering_trial is not None else best_trial
            if (restoring and repair_trial is not None and restoration_guard < config.trust_region
                    and (steering_trial is not None or (footprint_restoring
                         and repair_trial['minimum_footprint_clearance_m']
                         > validation['minimum_footprint_clearance_m']+1e-6))):
                # A linearized clearance constraint may miss the nonlinear
                # target by millimetres. Retry from the unchanged seed using
                # measured model error, never accepting an unsafe intermediate.
                restoration_guard += max(1e-6, config.clearance_required
                                         - repair_trial['minimum_footprint_clearance_m'])
                validation = dict(validation, critical_footprints=(
                    validation['critical_footprints']+repair_trial['critical_footprints']))
                history.append({'iteration': iteration, 'status': 'refine footprint model',
                                'linearization_guard_m': restoration_guard})
                continue
            termination = 'no validated descent step'
            break
        if not restoring and gain < 1e-5:
            termination = 'objective improvement tolerance'
            break
    improved = objective < ref.objective()*(1-1e-4)
    if not validation['valid']:
        raise ValueError('no footprint/steering-feasible validated line; '
                         'unsafe reference cannot be a fallback')
    return path, alpha, {'planner': 'minimum_curvature_sqp',
                         'optimized': bool(improved),
                         'fallback_used': bool(not improved and baseline['valid']),
                         'feasibility_restored': not baseline['valid'],
                         'reference_objective': ref.objective(), 'optimized_objective': objective,
                         'improvement_fraction': 1-objective/ref.objective(),
                         'validation': validation, 'reference_validation': baseline,
                         'iterations': history,
                         'termination': termination,
                         'limitation': ('Locally optimized curvature; '
                                        'no global optimum or lap-time claim.')}
