"""Generate a time-improving seed by smoothing steering variation along a corridor."""

import numpy as np
import osqp
from scipy import sparse

from autodrive_roboracer.minimum_curvature import linearization, path_from_offsets
from autodrive_roboracer.racing_reference import speed_profile
from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world, validate_path
from autodrive_roboracer.track_planning import arc_samples


def smooth_steering_seed(grid, corridor, config, limits, initial, iterations=12, power=2.):
    """Keep only dense-safe steps that reduce actual periodic envelope lap time.

    Minimize integral (d(delta)/ds)^2 ds, where delta=atan(L*kappa).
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

    def assess(value):
        path = path_from_offsets(corridor, value)
        validation = validate_path(grid, path, config)
        s, _, _, k, length = arc_samples(path, .04)
        v = speed_profile(s, k, length, limits)
        seconds = float(np.sum(2*np.diff(np.r_[s, length])/(v+np.roll(v, -1))))
        return path, validation, seconds

    path, validation, seconds = assess(alpha)
    if not validation['valid']:
        return alpha, []
    history = []
    for iteration in range(iterations):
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
        critical = validation['critical_footprints']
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
        lo = np.r_[np.maximum(lower-alpha, -config.trust_region),
                   -config.curvature_limit-k, config.clearance_required-dclear]
        hi = np.r_[np.minimum(upper-alpha, config.trust_region),
                   config.curvature_limit-k, np.full(len(dclear), np.inf)]
        scale = max(1., np.max(np.diag(h)))
        solver = osqp.OSQP()
        solver.setup(P=sparse.csc_matrix(h/scale), q=g/scale, A=matrix, l=lo, u=hi,
                     eps_abs=1e-6, eps_rel=1e-6, max_iter=10000, verbose=False,
                     polishing=True)
        result = solver.solve(raise_error=False)
        if (result.info.status_val not in (1, 2) or result.x is None
                or np.shape(result.x) != (n,) or not np.isfinite(result.x).all()):
            break
        accepted = False
        for step in (1., .5, .25, .125, .0625, .03125, .015625):
            proposed = alpha+step*result.x
            if np.any(proposed < lower-1e-6) or np.any(proposed > upper+1e-6):
                continue
            candidate, check, time = assess(proposed)
            if not check['valid'] or time >= seconds-1e-5:
                continue
            history.append(dict(iteration=iteration, power=power, before_s=seconds, after_s=time,
                                step=step))
            alpha, path, validation, seconds = proposed, candidate, check, time
            accepted = True
            break
        if not accepted:
            break
    return alpha, history
