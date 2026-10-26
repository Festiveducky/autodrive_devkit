"""Real-time nonlinear MPC: one condensed Gauss-Newton SQP update, then validate.

The geometric path, speed envelope, model derivatives and map distance field are
prepared once. Each call linearizes the nonlinear dynamics about a warm rollout,
solves one small OSQP problem in control increments, and checks the nonlinear result.
"""

import math
import time
from dataclasses import replace

import casadi as ca
import numpy as np
import osqp
from scipy import sparse

from autodrive_roboracer.nonlinear_mpc import integrate, bicycle_rhs, tracking_margins
from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world


class RealtimeMPC:
    def __init__(self, grid, vehicle, config):
        self.grid, self.vehicle, self.config = grid, vehicle, config
        self.warm = None
        self.preferred_margin, self.hard_margin = tracking_margins(vehicle, config)
        x, u = ca.SX.sym('x', 7), ca.SX.sym('u', 2)
        step = integrate(x, u, config)
        _, ax, ay = bicycle_rhs(x, u, config)
        grip = ax*ax+ay*ay
        self.model = ca.Function('rti_step', [x, u], [step])
        self.rollout_model = self.model.mapaccum(config.horizon)
        self.derivatives = ca.Function('rti_jacobian', [x, u], [
            ca.jacobian(step, x), ca.jacobian(step, u), grip,
            ca.jacobian(grip, x), ca.jacobian(grip, u)])
        self.derivative_batch = self.derivatives.map(config.horizon)
        self.grip_batch = ca.Function('grip', [x, u], [grip]).map(config.horizon)
        self.half_step = ca.Function('half_step', [x, u], [
            integrate(x, u, replace(config, dt=config.dt/2))]).map(config.horizon)
        self.offsets = footprint_offsets(vehicle)
        self.dense_offsets = footprint_offsets(vehicle, dense=True)
        self.qp = osqp.OSQP()
        delay = (config.actuator_delay+config.prediction_solve_time)/config.dt
        whole, fraction = int(math.floor(delay)), delay % 1
        self.queue_count = whole+1
        n = config.horizon
        self.input_matrix = np.zeros((2*n, 2*n))
        self.queue_matrix = np.zeros((2*n, 2*self.queue_count))
        for k in range(n):
            for source, weight in ((k-whole, 1-fraction), (k-whole-1, fraction)):
                target = self.input_matrix if source >= 0 else self.queue_matrix
                column = source if source >= 0 else source+self.queue_count
                target[2*k:2*k+2, 2*column:2*column+2] += weight*np.eye(2)
        self.slack_count = n+1 if config.clearance_slack_max > 0 else 0
        self.input_jacobian = np.pad(self.input_matrix.reshape(n, 2, 2*n),
                                     ((0, 0), (0, 0), (0, self.slack_count)))

    def effective_inputs(self, controls, queued=None):
        if queued is None:
            queued = np.zeros((self.queue_count, 2))
        return (self.input_matrix@controls.ravel()+self.queue_matrix@queued.ravel()).reshape(-1, 2)

    def rollout(self, state, controls, queued=None):
        effective = self.effective_inputs(controls, queued)
        return np.vstack((state, np.array(self.rollout_model(state, effective.T)).T))

    def seed(self, previous, refs):
        c, n = self.config, self.config.horizon
        controls = (np.column_stack((refs[:-1, 3],
                    np.arctan((c.lf+c.lr)*refs[:-1, 4]))) if self.warm is None
                    else np.vstack((self.warm[1:], self.warm[-1])))
        for k in range(n):
            prior = previous if k == 0 else controls[k-1]
            interval = c.control_period if k == 0 else c.dt
            controls[k] = np.clip(controls[k],
                                  prior+[-c.coast_deceleration*interval, -c.steering_rate*interval],
                                  prior+[c.acceleration*interval, c.steering_rate*interval])
            controls[k, 0] = np.clip(controls[k, 0], 0, refs[k, 3])
            controls[k, 1] = np.clip(controls[k, 1], -c.steering_limit, c.steering_limit)
        return controls

    def feasible(self, states, controls, previous, refs, queued=None):
        c = self.config
        if not np.isfinite(states).all() or not np.isfinite(controls).all():
            return False, 1e6, 0.
        delta = np.diff(np.vstack((previous, controls)), axis=0)
        intervals = np.full(c.horizon, c.dt)
        intervals[0] = c.control_period
        violation = max(0., float(-states[:, 3].min()),
                        float(states[:, 3].max()-c.maximum_speed-.5),
                        float(np.abs(states[:, 4]).max()-2),
                        float(np.abs(states[:, 5]).max()-6),
                        float(np.abs(states[:, 6]).max()-c.steering_limit),
                        float(-controls[:, 0].min()),
                        float((controls[:, 0]-refs[:-1, 3]).max()),
                        float(np.abs(controls[:, 1]).max()-c.steering_limit),
                        float((delta[:, 0]-c.acceleration*intervals).max()),
                        float((-delta[:, 0]-c.coast_deceleration*intervals).max()),
                        float((np.abs(delta[:, 1])-c.steering_rate*intervals).max()))
        effective = self.effective_inputs(controls, queued)
        grip = np.array(self.grip_batch(states[:-1].T, effective.T))
        violation = max(violation, float(grip.max())-(c.grip_fraction*c.friction*9.81)**2)
        # Validate model midpoints as well as shooting nodes at racing speeds.
        middle = np.array(self.half_step(states[:-1].T, effective.T)).T
        body_states = np.vstack((states, middle))
        rear = body_states[:, :2]-c.lr*np.column_stack((np.cos(body_states[:, 2]),
                                                       np.sin(body_states[:, 2])))
        body = footprint_world(rear, body_states[:, 2], self.dense_offsets)
        clearance = float(self.grid.clearance(body).min())
        required = self.hard_margin
        violation = max(violation, required-clearance)
        return violation <= .001, violation, clearance

    def solve(self, state, previous, references, queued_controls=None,
              _refine=True, _seed=None, _budget=None):
        started = time.monotonic()
        c, n = self.config, self.config.horizon
        budget = c.solve_deadline if _budget is None else _budget
        state, previous, refs = map(np.asarray, (state, previous, references))
        if (state.shape != (7,) or previous.shape != (2,) or refs.shape != (n+1, 5)
                or not all(np.isfinite(a).all() for a in (state, previous, refs))):
            self.warm = None
            return {'valid': False, 'status': 'invalid solver inputs', 'solve_s': 0.}
        try:
            queued = (np.tile(previous, (self.queue_count, 1)) if queued_controls is None
                      else np.asarray(queued_controls))
            if queued.shape != (self.queue_count, 2) or not np.isfinite(queued).all():
                raise ValueError('invalid queued actuator inputs')
            controls = self.seed(previous, refs) if _seed is None else _seed.copy()
            effective = self.effective_inputs(controls, queued)
            states = self.rollout(state, controls, queued)
            rear_poses = states[:, :2]-c.lr*np.column_stack((np.cos(states[:, 2]),
                                                             np.sin(states[:, 2])))
            dense_bodies = footprint_world(rear_poses, states[:, 2], self.dense_offsets)
            critical = np.argmin(self.grid.clearance(dense_bodies), axis=1)
            # The nearest point on a filled body need not be a corner/midpoint.
            # Include that active point explicitly in the next QP linearization.
            active_offsets = np.concatenate((
                np.tile(self.offsets[None], (n+1, 1, 1)),
                self.dense_offsets[critical, None, :]), axis=1)
            bodies = np.concatenate((footprint_world(rear_poses, states[:, 2], self.offsets),
                                     dense_bodies[np.arange(n+1), critical][:, None, :]), axis=1)
            body_distances = self.grid.clearance(bodies)
            body_normals = self.grid.gradient(bodies)
            control_variables = 2*n
            nv = control_variables+self.slack_count
            sensitivity = np.zeros((n+1, 7, nv))
            derivatives = []
            batch = [np.array(v) for v in self.derivative_batch(states[:-1].T, effective.T)]
            for k in range(n):
                a, b = batch[0][:, 7*k:7*k+7], batch[1][:, 2*k:2*k+2]
                sensitivity[k+1] = a@sensitivity[k]
                sensitivity[k+1] += b@self.input_jacobian[k]
                derivatives.append((float(batch[2][0, k]), batch[3][0, 7*k:7*k+7],
                                    batch[4][0, 2*k:2*k+2]))
            # Condense all states out: optimize only 2*N control increments.
            cost_rows, cost_errors = [], []
            rows, lower, upper = [], [], []

            def cost(jacobian, residual, weight):
                scale = math.sqrt(weight)
                cost_rows.append(scale*jacobian)
                cost_errors.append(scale*residual)

            def bound(row, lo, hi):
                rows.append(row)
                lower.append(lo)
                upper.append(hi)

            eye = np.eye(nv)
            for k in range(n+1):
                x, ref, s = states[k], refs[k], sensitivity[k]
                yaw = x[2]
                rear = x[:2]-c.lr*np.array([math.cos(yaw), math.sin(yaw)])
                rear_jac = s[:2]+c.lr*np.outer([math.sin(yaw), -math.cos(yaw)], s[2])
                tangent = np.array([math.cos(ref[2]), math.sin(ref[2])])
                normal = np.array([-tangent[1], tangent[0]])
                weight = 3 if k == n else 1
                cost(normal@rear_jac, normal@(rear-ref[:2]), weight*110)
                cost(tangent@rear_jac, tangent@(rear-ref[:2]), weight*5)
                angle = math.atan2(math.sin(yaw-ref[2]), math.cos(yaw-ref[2]))
                cost(s[2], angle, weight*60)
                cost(s[3], x[3]-ref[3], weight*10)
                cost(s[4], x[4], weight*.5)
                for axis, lo, hi in [(3, 0, c.maximum_speed+.5), (4, -2, 2),
                                     (5, -6, 6), (6, -c.steering_limit, c.steering_limit)]:
                    bound(s[axis], lo-x[axis], hi-x[axis])
                distance, normals = body_distances[k], body_normals[k]
                offsets = active_offsets[k]
                lever = np.column_stack((-math.sin(yaw)*offsets[:, 0]
                                         - math.cos(yaw)*offsets[:, 1],
                                         math.cos(yaw)*offsets[:, 0]
                                         - math.sin(yaw)*offsets[:, 1]))
                body_jac = rear_jac[None]+lever[:, :, None]*s[2][None, None, :]
                clear_jac = np.einsum('bi,bij->bj', normals, body_jac)
                active = distance <= .6
                margin = self.vehicle.safety_margin+self.vehicle.localization_margin
                if k > 0:
                    margin += .01
                rows.extend(clear_jac[active])
                # Hard body clearance and a separately penalized uncertainty buffer.
                hard_target = self.hard_margin if self.slack_count else margin
                lower.extend(hard_target-distance[active])
                upper.extend(np.full(active.sum(), np.inf))
                if self.slack_count:
                    soft = clear_jac[active].copy()
                    soft[:, control_variables+k] += 1.
                    rows.extend(soft)
                    lower.extend(margin-distance[active])
                    upper.extend(np.full(active.sum(), np.inf))
                    bound(eye[control_variables+k], 0., c.clearance_slack_max)
                    cost(eye[control_variables+k], 0., 1000.)
                if k == n:
                    continue
                local = eye[2*k:2*k+2]
                prior = previous if k == 0 else controls[k-1]
                interval = c.control_period if k == 0 else c.dt
                difference = controls[k]-prior
                change = local if k == 0 else local-eye[2*k-2:2*k]
                cost(local[0], controls[k, 0]-ref[3], .5)
                cost(local[1], controls[k, 1]-math.atan((c.lf+c.lr)*ref[4]), 2)
                cost(change[0], difference[0], .5)
                cost(change[1], difference[1], c.steering_change_weight)
                bound(local[0], -controls[k, 0], min(c.maximum_speed, ref[3])-controls[k, 0])
                bound(local[1], -c.steering_limit-controls[k, 1],
                      c.steering_limit-controls[k, 1])
                bound(change[0], -c.coast_deceleration*interval-difference[0],
                      c.acceleration*interval-difference[0])
                bound(change[1], -c.steering_rate*interval-difference[1],
                      c.steering_rate*interval-difference[1])
                grip, gx, gu = derivatives[k]
                bound(gx@s+gu@self.input_jacobian[k], -np.inf,
                      (c.grip_fraction*c.friction*9.81)**2-grip)
            # Trust region limits linearization error; final acceptance is nonlinear.
            for k in range(control_variables):
                bound(eye[k], -.15 if k % 2 == 0 else -.3,
                      .15 if k % 2 == 0 else .3)
            jacobian = np.asarray(cost_rows)
            hessian = 2*jacobian.T@jacobian+np.eye(nv)*1e-4
            gradient = 2*jacobian.T@np.asarray(cost_errors)
            if self.slack_count:
                gradient[control_variables:] += 50.
            prepared = time.monotonic()
            solver = self.qp
            solver.setup(P=sparse.csc_matrix(np.triu(hessian)), q=gradient,
                         A=sparse.csc_matrix(np.asarray(rows)), l=np.array(lower),
                         u=np.array(upper), verbose=False, polishing=True,
                         rho=1., adaptive_rho_interval=25,
                         eps_abs=5e-4, eps_rel=5e-4, max_iter=4000, time_limit=.020)
            result = solver.solve(raise_error=False)
            qp_finished = time.monotonic()
            best = None
            closest = (np.inf, None)
            candidates = [controls]
            if (result.info.status_val in (1, 2, 7, 8)
                    and result.x is not None and np.isfinite(result.x).all()):
                du = result.x[:control_variables].reshape(n, 2)
                candidates = [controls+alpha*du for alpha in (1., .5)]+[controls]
            for candidate in candidates:
                predicted = self.rollout(state, candidate, queued)
                valid, violation, clearance = self.feasible(
                    predicted, candidate, previous, refs, queued)
                if violation < closest[0]:
                    closest = (violation, candidate.copy())
                if valid:
                    best = (candidate, predicted, violation, clearance)
                    break
            elapsed = time.monotonic()-started
            if (best is None and _refine and 0 < closest[0] < .05
                    and elapsed < budget*.5):
                # Cold launch/active-body changes can need one more linearization.
                # Reuse the same measured state and references; never relax margins.
                refined = self.solve(state, previous, refs, queued_controls=queued, _refine=False,
                                     _seed=closest[1], _budget=budget-elapsed)
                total = time.monotonic()-started
                refined['prepare_s'] = refined.get('prepare_s', 0.)+prepared-started
                refined['qp_s'] = refined.get('qp_s', 0.)+qp_finished-prepared
                refined['solve_s'] = total
                refined['sqp_iterations'] = 2
                if total > budget:
                    refined.update(valid=False, failure_kind='deadline',
                                   status='RTI refinement deadline exceeded')
                    refined.pop('command', None)
                return refined
            if best is None or elapsed > budget:
                # A feasible late iterate may seed optimization, never actuation.
                self.warm = None if best is None else best[0].copy()
                return {'valid': False, 'status': 'RTI rejected: '+result.info.status,
                        'solve_s': elapsed, 'prepare_s': prepared-started,
                        'qp_s': qp_finished-prepared,
                        'failure_kind': 'deadline' if elapsed > budget
                        else 'nonlinear feasibility',
                        'constraint_violation': float(violation), 'clearance_m': float(clearance)}
            commands, predicted, violation, clearance = best
            self.warm = commands.copy()
            return {'valid': True, 'status': 'RTI '+result.info.status,
                    'solve_s': elapsed, 'prepare_s': prepared-started,
                    'qp_s': qp_finished-prepared, 'constraint_violation': violation,
                    'clearance_m': clearance, 'command': commands[0].tolist(),
                    'preferred_clearance_violation_m': max(0., self.preferred_margin-clearance),
                    'hard_clearance_m': self.hard_margin,
                    'prediction': predicted.tolist()}
        except Exception as exc:
            self.warm = None
            return {'valid': False, 'status': str(exc), 'solve_s': time.monotonic()-started}
