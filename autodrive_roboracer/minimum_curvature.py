"""Sequential convex QPs for a periodic, footprint-constrained geometric line."""

import json
import time
import numpy as np
import osqp
from scipy import sparse
from scipy.interpolate import CubicSpline

from autodrive_roboracer.track_geometry import (
    PeriodicPath, footprint_offsets, footprint_world, validate_path,
)
from autodrive_roboracer.planning_budget import expired, solver_budget
from autodrive_roboracer.planning_diagnostics import announce, validation_details


class SeedFeasibilityError(ValueError):
    """Preserve diagnostic evidence when no fully validated seed can be exported."""
    def __init__(self, message, diagnostics):
        super().__init__(message)
        self.diagnostics = diagnostics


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


def optimize_line(grid, corridor, config, max_seconds=60., candidate_score=None):
    """Return a validated local minimum candidate or a validated centerline fallback.

    The search minimizes integral curvature squared. When candidate_score is
    supplied, retain the fastest fully validated seed found during that search.
    A later planner further optimizes lap time; neither stage is globally optimal.
    """
    started = time.monotonic()
    if max_seconds is not None and (not np.isfinite(max_seconds) or max_seconds <= 0):
        raise ValueError('geometric planning budget must be positive and finite')
    deadline = None if max_seconds is None else started+max_seconds
    ref = corridor.reference
    baseline = validate_path(grid, ref, config, debug_label='geometric reference')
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
    best_scored = None
    score_history = []

    def retain_fast_seed(iteration):
        nonlocal best_scored
        if candidate_score is None or not validation['valid']:
            return
        seconds = float(candidate_score(path))
        if not np.isfinite(seconds) or seconds <= 0:
            raise ValueError('seed lap-time score must be positive and finite')
        score_history.append(dict(iteration=iteration, estimated_lap_s=seconds,
                                  curvature_objective=objective))
        announce('geometric_seed_time', 'checked', **score_history[-1])
        if best_scored is None or seconds < best_scored[0]:
            best_scored = (seconds, path, alpha.copy(), objective, validation)
            announce('geometric_seed_time', 'new_best', iteration=iteration, estimated_lap_s=seconds)

    retain_fast_seed(-1)
    print(json.dumps(dict(stage='geometric_seed', peak_curvature_per_m=baseline['peak_curvature_per_m'],
                          curvature_limit_per_m=config.curvature_limit,
                          minimum_clearance_m=baseline['minimum_footprint_clearance_m'])), flush=True)
    restoration_guard = 0.
    termination = 'iteration_limit'
    trust_region = config.trust_region
    rejection_retries = 0
    attempts = 0
    for iteration in range(config.max_iterations):
        if expired(deadline):
            termination = 'time budget; retained last validated line'
            break
        attempts += 1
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
        lo = np.r_[np.maximum(lower-alpha, -trust_region), -limit-k,
                   config.clearance_required+(restoration_guard if restoring else 0.)
                   - dclear]
        hi = np.r_[np.minimum(upper-alpha, trust_region), limit-k,
                   np.full(len(dclear), np.inf)]
        solver = osqp.OSQP()
        try:
            # Curvature derivatives grow as nodal spacing shrinks. Normalize the
            # objective (not the geometric constraints) so an equivalent QP does
            # not stall on a large, arbitrary objective-unit dual residual.
            objective_scale = max(1., float(np.max(np.diag(h))))
            budget_settings = solver_budget(deadline)
            announce('geometric_qp', 'started', iteration=iteration,
                     solve_cap_s=budget_settings.get('time_limit'), trust_region_m=trust_region,
                     elapsed_s=time.monotonic()-started)
            solver.setup(P=sparse.csc_matrix(h/objective_scale), q=g/objective_scale,
                         A=matrix, l=lo, u=hi,
                         eps_abs=1e-6, eps_rel=1e-6, max_iter=20000,
                         verbose=False, polishing=True, adaptive_rho_interval=50,
                         **budget_settings)
            solution = solver.solve(raise_error=False)
            announce('geometric_qp', 'completed', iteration=iteration, status=solution.info.status,
                     solve_s=getattr(solution.info, 'run_time', None),
                     solver_iterations=getattr(solution.info, 'iter', None),
                     primal_residual=getattr(solution.info, 'prim_res', None),
                     dual_residual=getattr(solution.info, 'dual_res', None),
                     limited=solution.info.status_val in (7, 8))
        except Exception as exc:
            history.append({'iteration': iteration, 'status': f'solver exception: {exc}'})
            termination = 'QP exception; retained last validated line'
            break
        # An approximate QP solution is only a proposal: the dense nonlinear
        # footprint/curvature validator below decides whether it can be used.
        # An iteration/time limit does not prove geometric infeasibility. Treat
        # a finite approximate solution as a proposal, exactly as in the timing
        # planner. Offset bounds and dense nonlinear checks remain authoritative.
        if (solution.info.status_val not in (1, 2, 7, 8)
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
                announce('geometric_step', 'rejected', iteration=iteration, step_scale=scale,
                         reasons=['corridor offset bounds'])
                continue
            candidate = path_from_offsets(corridor, candidate_alpha)
            trial_objective = candidate.objective()
            if not restoring and trial_objective >= objective - 1e-9:
                announce('geometric_step', 'rejected', iteration=iteration, step_scale=scale,
                         reasons=['no objective improvement'], objective=trial_objective)
                continue
            trial_validation = validate_path(grid, candidate, config,
                                             require_steering=not restoring,
                                             debug_label=f'geometric iteration {iteration}, scale {scale}')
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
                announce('geometric_step', 'rejected', iteration=iteration, step_scale=scale,
                         **validation_details(trial_validation))
                continue
            if (steering_restoring and not footprint_restoring
                    and trial_validation['peak_curvature_per_m'] >= previous_peak-1e-6):
                announce('geometric_step', 'rejected', iteration=iteration, step_scale=scale,
                         reasons=['steering restoration did not improve curvature'])
                continue
            # This validator used relaxed steering solely for the private step.
            # The public validation flag always includes the physical limit.
            trial_validation = validate_path(grid, candidate, config,
                                             debug_label=f'geometric iteration {iteration}, full steering check')
            gain = objective-trial_objective
            alpha, path, validation = candidate_alpha, candidate, trial_validation
            objective = trial_objective
            history.append({'iteration': iteration, 'status': 'accepted',
                            'phase': ('footprint_restoration' if footprint_restoring else
                                      'curvature_restoration' if restoring else 'descent'),
                            'objective': objective, 'step_scale': scale,
                            'max_step_m': float(np.max(np.abs(scale*solution.x))),
                            'qp_status': solution.info.status,
                            'peak_curvature_per_m': validation['peak_curvature_per_m'],
                            'minimum_clearance_m': validation['minimum_footprint_clearance_m']})
            print(json.dumps(dict(stage='geometric_seed', **history[-1])), flush=True)
            accepted = True
            retain_fast_seed(iteration)
            rejection_retries = 0
            break
        if not accepted:
            if expired(deadline):
                termination = 'time budget; retained last validated line'
                break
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
                announce('geometric_retry', 'refining_footprint_model', iteration=iteration,
                         linearization_guard_m=restoration_guard)
                continue
            if (rejection_retries < 3 and trust_region > .005 and not expired(deadline)
                    and iteration+1 < config.max_iterations):
                rejection_retries += 1
                trust_region *= .5
                if best_trial is not None:
                    validation = dict(validation, critical_footprints=(
                        validation['critical_footprints']+best_trial['critical_footprints']))
                event = dict(iteration=iteration, status='retry after rejected steps',
                             retry=rejection_retries, maximum_retries=3, trust_region_m=trust_region)
                history.append(event)
                announce('geometric_retry', 'rebuilding_qp', **event)
                continue
            termination = f'no validated descent step after {rejection_retries} QP retries'
            break
        if not restoring and gain < 1e-5:
            termination = 'objective improvement tolerance'
            break
    if best_scored is not None:
        seconds, path, alpha, objective, validation = best_scored
        announce('geometric_seed_time', 'selected', estimated_lap_s=seconds,
                 reason='fastest fully validated seed under controller limits')
    improved = objective < ref.objective()*(1-1e-4)
    announce('geometric_seed', 'search_stopped', reason=termination, attempts=attempts,
             accepted_steps=sum(item['status'] == 'accepted' for item in history),
             elapsed_s=time.monotonic()-started, objective=objective,
             **validation_details(validation))
    if not validation['valid']:
        raise SeedFeasibilityError('no footprint/steering-feasible validated line; '
                                  'unsafe reference cannot be a fallback',
                                  dict(termination=termination, reference_validation=baseline,
                                       last_private_validation=validation, iterations=history,
                                       planning_seconds=time.monotonic()-started))
    return path, alpha, {'planner': 'minimum_curvature_sqp',
                         'optimized': bool(improved),
                         'fallback_used': bool(not improved and baseline['valid']),
                         'feasibility_restored': not baseline['valid'],
                         'reference_objective': ref.objective(), 'optimized_objective': objective,
                         'improvement_fraction': 1-objective/ref.objective(),
                         'validation': validation, 'reference_validation': baseline,
                         'iterations': history,
                         'termination': termination,
                         'planning_seconds': time.monotonic()-started,
                         'search_budget_seconds': max_seconds,
                         'seed_selection': 'predicted_lap_time' if candidate_score is not None else 'curvature',
                         'seed_time_candidates': score_history,
                         'seed_estimated_lap_s': None if best_scored is None else best_scored[0],
                         'limitation': ('Local curvature exploration with optional model-time seed selection; '
                                        'no global optimum or simulator lap-time guarantee.')}
