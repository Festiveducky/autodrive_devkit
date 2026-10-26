"""Shared bicycle model and offline IPOPT comparator; live MPC uses realtime_mpc."""

from dataclasses import dataclass
import math
import time

import casadi as ca
import numpy as np

from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world


@dataclass
class MPCConfig:
    model_mode: str = 'blended'
    horizon: int = 15
    dt: float = .10
    control_period: float = .05
    mass: float = 3.5
    inertia: float = .06
    lf: float = .165
    lr: float = .165
    front_stiffness: float = 40.
    rear_stiffness: float = 40.
    friction: float = .6
    grip_fraction: float = .5
    lateral_acceleration: float = .8
    maximum_throttle: float = .30
    throttle_rise_rate: float = .5
    clearance_slack_max: float = 0.
    blend_speed: float = 1.0
    steering_time_constant: float = .05
    actuator_delay: float = .15
    speed_time_constant: float = .4
    acceleration: float = .6
    coast_deceleration: float = .25
    maximum_speed: float = 12.
    steering_limit: float = .35
    steering_gain: float = .52
    steering_feedback_gain: float = .97
    steering_rate: float = 1.5
    steering_change_weight: float = 100.
    solve_deadline: float = .08
    prediction_solve_time: float = .03
    sensor_timeout: float = .3
    maximum_tracking_error: float = .65

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0
               for k, v in vars(self).items() if k not in ('model_mode', 'clearance_slack_max')):
            raise ValueError('MPC parameters must be positive and finite')
        if (self.horizon < 5 or self.dt > .2 or self.control_period > self.dt
                or self.maximum_speed > 12
                or self.grip_fraction > 1 or self.maximum_throttle > 1):
            raise ValueError('unsupported horizon, timestep or unvalidated speed')
        if self.model_mode not in ('blended', 'kinematic'):
            raise ValueError('model_mode must be blended or kinematic')
        if not math.isfinite(self.clearance_slack_max) or not 0 <= self.clearance_slack_max <= .1:
            raise ValueError('clearance slack must stay inside the localization allowance')


def tracking_margins(vehicle, config):
    """Slack may consume uncertainty allowance, never the physical safety margin."""
    if config.clearance_slack_max > vehicle.localization_margin:
        raise ValueError('clearance slack exceeds the localization allowance')
    preferred = vehicle.safety_margin+vehicle.localization_margin
    return preferred, preferred-config.clearance_slack_max


def coasting_steering(enabled, local_healthy, last_tracking, now, last_steering,
                      maximum_age=.25):
    """Bounded continuation during a transient pause, never after a latched stop.

    Zero throttle is enforced by the caller. This is a brief steering-command
    lease, not a safe stopping-trajectory guarantee or a substitute for braking.
    """
    if (not enabled or not local_healthy or last_tracking is None
            or not 0 <= now-last_tracking <= maximum_age):
        return 0.
    return float(last_steering)


def normalized_steering(angle, config):
    """Physical front angle -> normalized simulator COMMAND, not feedback units."""
    return float(np.clip(angle/config.steering_gain, -1., 1.))


def measured_steering(feedback, config):
    """Simulator angle feedback -> effective physical angle (different conversion)."""
    return float(feedback*config.steering_feedback_gain)


def actuator_angle_at(stamp, samples, commands, config):
    """Time-align angle feedback; predict only after its latest known sample."""
    if not samples.samples:
        return None
    latest, value = samples.samples[-1]
    if stamp <= latest:
        result = samples.at(stamp)
        return None if result is None else float(result)
    if stamp-latest > config.sensor_timeout:
        return None
    angle, current = float(value), latest
    for _ in range(int(math.ceil((stamp-latest)/.025))):
        step = min(.025, stamp-current)
        target = angle
        for sent, command in reversed(commands):
            if sent <= current+step/2-config.actuator_delay:
                target = float(command[1])
                break
        angle += (1-math.exp(-step/config.steering_time_constant))*(target-angle)
        current += step
    return angle


def bicycle_rhs(x, u, c):
    """CoM state [x,y,yaw,vx,vy,r,delta]; controls [speed_command,steer_command]."""
    _, _, yaw, vx, vy, r, delta = [x[i] for i in range(7)]
    desired, steer = u[0], u[1]
    error = (desired-vx)/c.speed_time_constant
    acceleration = ca.if_else(error >= 0, c.acceleration*ca.tanh(error/c.acceleration),
                              c.coast_deceleration*ca.tanh(error/c.coast_deceleration))
    length = c.lf+c.lr
    if c.model_mode == 'kinematic':
        # Rear-axle no-slip geometry, expressed at the CoM for the shared interface.
        rate = vx*ca.tan(delta)/length
        lateral = c.lr*rate
        return ca.vertcat(vx*ca.cos(yaw)-lateral*ca.sin(yaw),
                          vx*ca.sin(yaw)+lateral*ca.cos(yaw), rate, acceleration,
                          (lateral-vy)/.05, (rate-r)/.05,
                          (steer-delta)/c.steering_time_constant), acceleration, vx*rate
    normal_f, normal_r = c.mass*9.81*c.lr/length, c.mass*9.81*c.lf/length
    speed = ca.sqrt(vx*vx+.15**2)
    alpha_f = delta-ca.atan2(vy+c.lf*r, speed)
    alpha_r = -ca.atan2(vy-c.lr*r, speed)
    remaining = ca.sqrt(ca.fmax(.05, 1-(acceleration/(c.friction*9.81))**2))
    cap_f, cap_r = c.friction*normal_f*remaining, c.friction*normal_r*remaining
    fy_f = cap_f*ca.tanh(c.front_stiffness*alpha_f/cap_f)
    fy_r = cap_r*ca.tanh(c.rear_stiffness*alpha_r/cap_r)
    blend = vx*vx/(vx*vx+c.blend_speed**2)
    kinematic_r = vx*ca.tan(delta)/length
    dvx = acceleration+blend*(r*vy-fy_f*ca.sin(delta)/c.mass)
    dvy = (blend*((fy_f*ca.cos(delta)+fy_r)/c.mass-r*vx)
           + (1-blend)*(c.lr*kinematic_r-vy)/.12)
    dr = (blend*(c.lf*fy_f*ca.cos(delta)-c.lr*fy_r)/c.inertia
          + (1-blend)*(kinematic_r-r)/.12)
    rhs = ca.vertcat(vx*ca.cos(yaw)-vy*ca.sin(yaw),
                     vx*ca.sin(yaw)+vy*ca.cos(yaw), r, dvx, dvy, dr,
                     (steer-delta)/c.steering_time_constant)
    lateral_acceleration = (blend*(fy_f*ca.cos(delta)+fy_r)/c.mass
                            + (1-blend)*vx*kinematic_r)
    return rhs, acceleration, lateral_acceleration


def rk4_step(x, u, c, h):
    k1 = bicycle_rhs(x, u, c)[0]
    k2 = bicycle_rhs(x+h*k1/2, u, c)[0]
    k3 = bicycle_rhs(x+h*k2/2, u, c)[0]
    k4 = bicycle_rhs(x+h*k3, u, c)[0]
    return x+h*(k1+2*k2+2*k3+k4)/6


def integrate(x, u, c):
    # Keep the fastest steering pole resolved when testing a quicker actuator.
    substeps = int(math.ceil(c.dt/min(.025, .5*c.steering_time_constant)))
    for _ in range(substeps):
        x = rk4_step(x, u, c, c.dt/substeps)
    return x


class NonlinearMPC:
    """Multiple shooting with nonlinear map/body and combined-grip constraints."""

    def __init__(self, grid, vehicle, config):
        self.grid, self.vehicle, self.config = grid, vehicle, config
        self.warm = None
        c, n = config, config.horizon
        x = ca.SX.sym('state', 7, n+1)
        u = ca.SX.sym('command', 2, n)
        p = ca.SX.sym('parameters', 7+2+5*(n+1))
        refs = ca.reshape(p[9:], 5, n+1)
        gx = (np.arange(grid.free.shape[1])+.5)*grid.resolution
        gy = (np.arange(grid.free.shape[0])+.5)*grid.resolution
        distance = grid.distance-math.sqrt(2)*grid.resolution
        sdf = ca.interpolant('sdf', 'linear', [gx, gy], distance.ravel(order='C'))
        constraints, lo, hi = [x[:, 0]-p[:7]], [np.zeros(7)], [np.zeros(7)]
        objective = 0
        offsets = footprint_offsets(vehicle)
        for k in range(n+1):
            rear = x[:2, k]-c.lr*ca.vertcat(ca.cos(x[2, k]), ca.sin(x[2, k]))
            ref = refs[:, k]
            difference = rear-ref[:2]
            lateral = -ca.sin(ref[2])*difference[0]+ca.cos(ref[2])*difference[1]
            along = ca.cos(ref[2])*difference[0]+ca.sin(ref[2])*difference[1]
            angle = ca.atan2(ca.sin(x[2, k]-ref[2]), ca.cos(x[2, k]-ref[2]))
            cost = (110*lateral*lateral+5*along*along+60*angle*angle
                    + 10*(x[3, k]-ref[3])**2+.5*x[4, k]**2)
            objective += (3 if k == n else 1)*cost
            for bx, by in offsets:
                q = rear+ca.vertcat(ca.cos(x[2, k])*bx-ca.sin(x[2, k])*by,
                                    ca.sin(x[2, k])*bx+ca.cos(x[2, k])*by)
                local = ca.DM(grid.rotation.T)@(q-ca.DM(grid.origin[:2]))
                constraints.extend([local, sdf(local)])
                lo.extend([np.array([gx[0], gy[0]]),
                           np.array([vehicle.safety_margin+vehicle.localization_margin])])
                hi.extend([np.array([gx[-1], gy[-1]]), np.array([np.inf])])
            if k == n:
                continue
            constraints.append(x[:, k+1]-integrate(x[:, k], u[:, k], c))
            lo.append(np.zeros(7))
            hi.append(np.zeros(7))
            previous = p[7:9] if k == 0 else u[:, k-1]
            du = u[:, k]-previous
            constraints.append(du)
            interval = c.control_period if k == 0 else c.dt
            lo.append(np.array([-c.coast_deceleration*interval, -c.steering_rate*interval]))
            hi.append(np.array([c.acceleration*interval, c.steering_rate*interval]))
            constraints.append(u[0, k]-ref[3])
            lo.append(np.array([-np.inf]))
            hi.append(np.array([0.]))
            _, ax, ay = bicycle_rhs(x[:, k], u[:, k], c)
            constraints.append(ax*ax+ay*ay)
            lo.append(np.array([0.]))
            hi.append(np.array([(c.grip_fraction*c.friction*9.81)**2]))
            ff = ca.atan((c.lf+c.lr)*ref[4])
            objective += (2*(u[1, k]-ff)**2+10*du[1]**2+.5*du[0]**2
                          + .5*(u[0, k]-ref[3])**2)
        z = ca.vertcat(ca.reshape(x, -1, 1), ca.reshape(u, -1, 1))
        lower_state = [-np.inf, -np.inf, -np.inf, 0, -2, -6, -c.steering_limit]
        upper_state = [np.inf, np.inf, np.inf, c.maximum_speed+.5, 2, 6, c.steering_limit]
        self.lbz = np.r_[np.tile(lower_state, n+1), np.tile([0, -c.steering_limit], n)]
        self.ubz = np.r_[np.tile(upper_state, n+1), np.tile([c.maximum_speed, c.steering_limit], n)]
        self.lbg, self.ubg = np.concatenate(lo), np.concatenate(hi)
        options = {'print_time': False, 'ipopt.print_level': 0, 'ipopt.sb': 'yes',
                   'ipopt.max_iter': 80, 'ipopt.tol': 1e-4, 'ipopt.acceptable_tol': 2e-3,
                   'ipopt.max_wall_time': c.solve_deadline*.8,
                   'ipopt.bound_relax_factor': 0., 'ipopt.warm_start_init_point': 'yes',
                   'ipopt.hessian_approximation': 'limited-memory',
                   'ipopt.mu_strategy': 'adaptive'}
        self.solver = ca.nlpsol('tracker', 'ipopt', {'x': z, 'p': p,
                                'f': objective, 'g': ca.vertcat(*constraints)}, options)
        self.constraint_function = ca.Function('constraints', [z, p], [ca.vertcat(*constraints)])
        self.model = ca.Function('step', [x[:, 0], u[:, 0]], [integrate(x[:, 0], u[:, 0], c)])

    def solve(self, state, previous, references):
        c, n = self.config, self.config.horizon
        start = time.monotonic()
        state, previous, references = map(np.asarray, (state, previous, references))
        if (state.shape != (7,) or previous.shape != (2,)
                or references.shape != (n+1, 5)
                or not all(np.isfinite(a).all() for a in (state, previous, references))):
            self.warm = None
            return {'valid': False, 'status': 'invalid solver inputs', 'solve_s': 0.}
        parameters = np.r_[state, previous, references.ravel()]
        guess_x = np.tile(state[:, None], (1, n+1))
        guess_u = (np.tile(previous[:, None], (1, n)) if self.warm is None
                   else self.warm[7*(n+1):].reshape(2, n, order='F').copy())
        for k in range(n):
            guess_x[:, k+1] = np.array(self.model(guess_x[:, k], guess_u[:, k])).ravel()
        guess = np.r_[guess_x.ravel(order='F'), guess_u.ravel(order='F')]
        try:
            result = self.solver(x0=guess, p=parameters, lbx=self.lbz, ubx=self.ubz,
                                 lbg=self.lbg, ubg=self.ubg)
            solution = np.array(result['x']).ravel()
            status = self.solver.stats()['return_status']
            if not np.isfinite(solution).all():
                raise ValueError('nonfinite solver output')
            # Reintegrate the candidate controls from the measured initial state.
            # This removes unfinished multiple-shooting defects, then ALL bounds
            # are evaluated again on the repaired physical trajectory.
            controls = solution[7*(n+1):].reshape(2, n, order='F').T
            for k in range(n):
                prior = previous if k == 0 else controls[k-1]
                interval = c.control_period if k == 0 else c.dt
                controls[k] = np.clip(controls[k],
                                      prior+[-c.coast_deceleration*interval,
                                             -c.steering_rate*interval],
                                      prior+[c.acceleration*interval, c.steering_rate*interval])
                controls[k, 0] = np.clip(controls[k, 0], 0, references[k, 3])
                controls[k, 1] = np.clip(controls[k, 1], -c.steering_limit, c.steering_limit)
            states = np.empty((n+1, 7))
            states[0] = state
            for k in range(n):
                states[k+1] = np.array(self.model(states[k], controls[k])).ravel()
            solution = np.r_[states.T.ravel(order='F'), controls.T.ravel(order='F')]
            g = np.array(self.constraint_function(solution, parameters)).ravel()
            residual = max(float(np.max(self.lbg-g)), float(np.max(g-self.ubg)),
                           float(np.max(self.lbz-solution)), float(np.max(solution-self.ubz)), 0.)
            # A time-limited feasible iterate may be used, but never an expired,
            # nonfinite, or constraint-violating result. This is not an optimality claim.
            valid = (status in ('Solve_Succeeded', 'Solved_To_Acceptable_Level',
                                'Maximum_WallTime_Exceeded', 'Maximum_Iterations_Exceeded')
                     and residual < .001 and np.isfinite(solution).all())
            states = solution[:7*(n+1)].reshape(7, n+1, order='F').T
            controls = solution[7*(n+1):].reshape(2, n, order='F').T
            rear = states[:, :2]-c.lr*np.column_stack((np.cos(states[:, 2]), np.sin(states[:, 2])))
            bodies = footprint_world(
                rear, states[:, 2], footprint_offsets(self.vehicle, dense=True))
            clearance = float(self.grid.clearance(bodies).min())
            valid &= clearance >= self.vehicle.safety_margin+self.vehicle.localization_margin-.002
            elapsed = time.monotonic()-start
            valid &= elapsed <= c.solve_deadline
            if valid:
                shifted_x = np.vstack((states[1:], states[-1]))
                shifted_u = np.vstack((controls[1:], controls[-1]))
                self.warm = np.r_[shifted_x.T.ravel(order='F'), shifted_u.T.ravel(order='F')]
            else:
                self.warm = None
            return {'valid': bool(valid), 'status': status, 'solve_s': elapsed,
                    'constraint_violation': residual, 'clearance_m': clearance,
                    'command': controls[0].tolist(), 'prediction': states.tolist()}
        except Exception as exc:
            self.warm = None
            return {'valid': False, 'status': str(exc), 'solve_s': time.monotonic()-start}
